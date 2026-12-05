#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# FallWatch - Copyright (C) 2026 TECHBUDDY-1270
#
# This program is free software; you can redistribute it and/or modify it
# under the terms of the GNU General Public License as published by the Free
# Software Foundation; either version 2 of the License, or (at your option)
# any later version. It is distributed WITHOUT ANY WARRANTY; see the file
# LICENSE for details.
"""
make_map.py - build map.bin for the FallWatch from OpenStreetMap data.

It keeps the roads and footpaths around your home, converts them to local
metres, and pre-computes the shortest walking path from every road point back
home. The watch then only has to follow "next step home" links.

Needs only the Python standard library (Python 3.8+).

Examples
--------
  # download roads within 3 km of home from the Overpass API and build the map
  python make_map.py --home 12.971599 77.594566 --radius 3000

  # or use a file you exported yourself (openstreetmap.org > Export > .osm)
  python make_map.py --home 12.971599 77.594566 --osm export.osm

Copy the resulting map.bin to the root of a FAT32 micro SD card.
Map data (c) OpenStreetMap contributors, ODbL.
"""
import argparse
import heapq
import math
import struct
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

# Public Overpass servers are often busy (HTTP 429/502/503/504), so several
# mirrors are tried in turn, with a pause between rounds.
OVERPASS_URLS = [
    "https://overpass-api.de/api/interpreter",
    "https://overpass.private.coffee/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
]
RETRY_CODES = {429, 500, 502, 503, 504}
R_EARTH = 6371000.0

ROAD_MAJOR, ROAD_MINOR, ROAD_PATH = 0, 1, 2
MAJOR = {"motorway", "motorway_link", "trunk", "trunk_link", "primary", "primary_link",
         "secondary", "secondary_link", "tertiary", "tertiary_link"}
MINOR = {"unclassified", "residential", "living_street", "service", "road", "busway"}
PATH = {"footway", "path", "pedestrian", "steps", "cycleway", "track", "bridleway", "corridor"}
SKIP = {"construction", "proposed", "abandoned", "platform", "raceway", "bus_stop", "elevator"}
NO_WALK = {"motorway", "motorway_link", "trunk", "trunk_link"}   # drawn, but never routed on


def fetch_overpass(lat, lon, radius, urls=None, rounds=3, sleep=time.sleep):
    query = f"""
[out:xml][timeout:180];
way["highway"](around:{radius},{lat},{lon});
(._;>;);
out body;
"""
    data = urllib.parse.urlencode({"data": query}).encode()
    urls = urls or OVERPASS_URLS
    print(f"Downloading roads within {radius} m from the Overpass API ...")
    last = None
    for rnd in range(rounds):
        for url in urls:
            host = urllib.parse.urlparse(url).netloc
            req = urllib.request.Request(url, data=data,
                                         headers={"User-Agent": "FallWatch-make_map/1.0"})
            try:
                with urllib.request.urlopen(req, timeout=240) as r:
                    body = r.read()
                if b"<osm" not in body[:2000]:
                    raise ValueError("reply is not OSM data (server overloaded?)")
                return body
            except urllib.error.HTTPError as e:
                last = f"HTTP {e.code}"
                retry = e.code in RETRY_CODES
            except (urllib.error.URLError, TimeoutError, ValueError, OSError) as e:
                last = str(getattr(e, "reason", e))
                retry = True
            print(f"  {host}: {last}" + ("  - trying the next server" if retry else ""))
            if not retry:
                break
        if rnd < rounds - 1:
            wait = 10 * (rnd + 1)
            print(f"All servers busy, waiting {wait} s and retrying ({rnd + 2}/{rounds}) ...")
            sleep(wait)
    sys.exit(f"Could not download map data (last error: {last}).\n"
             "Try again in a few minutes, use a smaller --radius (e.g. 2000), or download\n"
             "the roads yourself on https://overpass-turbo.eu (Export > raw OSM data)\n"
             "and run this script with --osm yourfile.osm")


def parse_osm(source):
    """Return (nodes{id:(lat,lon)}, ways[(tags, [node ids])])."""
    nodes, ways = {}, []
    for _, el in ET.iterparse(source, events=("end",)):
        if el.tag == "node":
            nodes[int(el.get("id"))] = (float(el.get("lat")), float(el.get("lon")))
            el.clear()
        elif el.tag == "way":
            tags = {t.get("k"): t.get("v") for t in el.findall("tag")}
            refs = [int(n.get("ref")) for n in el.findall("nd")]
            if "highway" in tags:
                ways.append((tags, refs))
            el.clear()
    return nodes, ways


def classify(tags):
    hw = tags.get("highway", "")
    if hw in SKIP or tags.get("area") == "yes":
        return None, False
    if hw in MAJOR:
        t = ROAD_MAJOR
    elif hw in PATH:
        t = ROAD_PATH
    elif hw in MINOR:
        t = ROAD_MINOR
    else:
        t = ROAD_MINOR
    walkable = hw not in NO_WALK
    if tags.get("foot") in ("no", "private"):
        walkable = False
    if tags.get("access") in ("no", "private") and tags.get("foot") not in ("yes", "designated", "permissive"):
        walkable = False
    return t, walkable


def build(home_lat, home_lon, nodes, ways, radius):
    cos0 = math.cos(math.radians(home_lat))

    def xy(lat, lon):
        return (math.radians(lon - home_lon) * R_EARTH * cos0,
                math.radians(lat - home_lat) * R_EARTH)

    limit = min(radius * 1.5, 30000.0) if radius else 30000.0

    index = {}           # osm id -> our index
    coords = []          # float (x, y)
    out_ways = []        # (type, [our indices])
    edges = {}           # our index -> list of (neighbour, metres)

    def node_index(osm_id):
        if osm_id in index:
            return index[osm_id]
        if osm_id not in nodes:
            return None
        x, y = xy(*nodes[osm_id])
        if abs(x) > limit or abs(y) > limit:
            return None
        index[osm_id] = len(coords)
        coords.append((x, y))
        return index[osm_id]

    for tags, refs in ways:
        t, walkable = classify(tags)
        if t is None:
            continue
        cost_factor = 1.5 if tags.get("highway") == "steps" else 1.0
        run = []
        for ref in refs + [None]:                     # None flushes the last run
            idx = node_index(ref) if ref is not None else None
            if idx is not None:
                if not run or run[-1] != idx:
                    run.append(idx)
                continue
            # node missing / out of range / end of way: flush the current run
            if len(run) >= 2:
                for i in range(0, len(run) - 1, 65000):        # uint16 point count
                    part = run[i:i + 65001]
                    if len(part) >= 2:
                        out_ways.append((t, part))
                if walkable:
                    for a, b in zip(run, run[1:]):
                        d = math.dist(coords[a], coords[b]) * cost_factor
                        edges.setdefault(a, []).append((b, d))
                        edges.setdefault(b, []).append((a, d))
            run = []

    if not coords:
        sys.exit("No roads found - check the coordinates / radius / .osm file.")

    # Home = nearest walkable node to (0, 0)
    routable = [i for i in edges]
    if not routable:
        sys.exit("No walkable roads found near home.")
    home_node = min(routable, key=lambda i: coords[i][0] ** 2 + coords[i][1] ** 2)
    home_gap = math.hypot(*coords[home_node])

    # Dijkstra from home over the walking graph -> shortest-path tree
    n = len(coords)
    dist = [math.inf] * n
    parent = [-2] * n
    dist[home_node] = 0.0
    parent[home_node] = -1
    pq = [(0.0, home_node)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        for v, w in edges.get(u, ()):
            nd = d + w
            if nd < dist[v]:
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd, v))

    return coords, out_ways, parent, dist, home_node, home_gap


def write_map(path, home_lat, home_lon, coords, out_ways, parent, dist, home_node):
    ref_count = sum(len(r) for _, r in out_ways)
    with open(path, "wb") as f:
        f.write(struct.pack("<4sHHiiiIII", b"WMAP", 1, 0,
                            round(home_lat * 1e7), round(home_lon * 1e7),
                            home_node, len(coords), len(out_ways), ref_count))
        for i, (x, y) in enumerate(coords):
            d = dist[i]
            f.write(struct.pack("<hhiI",
                                max(-32767, min(32767, round(x))),
                                max(-32767, min(32767, round(y))),
                                parent[i],
                                0xFFFFFFFF if math.isinf(d) else min(int(round(d)), 0xFFFFFFFE)))
        for t, refs in out_ways:
            f.write(struct.pack("<BBH", t, 0, len(refs)))
            f.write(struct.pack(f"<{len(refs)}I", *refs))
    return ref_count


def main():
    ap = argparse.ArgumentParser(description="Build FallWatch map.bin from OpenStreetMap")
    ap.add_argument("--home", nargs=2, type=float, required=True, metavar=("LAT", "LON"))
    ap.add_argument("--radius", type=float, default=3000, help="metres around home (default 3000)")
    ap.add_argument("--osm", help="use this .osm XML file instead of downloading")
    ap.add_argument("--save-osm", help="also save the downloaded .osm XML here")
    ap.add_argument("--out", default="map.bin")
    a = ap.parse_args()
    lat, lon = a.home

    if a.osm:
        source = a.osm
    else:
        raw = fetch_overpass(lat, lon, int(a.radius))
        if a.save_osm:
            with open(a.save_osm, "wb") as f:
                f.write(raw)
        import io
        source = io.BytesIO(raw)

    nodes, ways = parse_osm(source)
    print(f"OSM: {len(nodes)} nodes, {len(ways)} highway ways")
    coords, out_ways, parent, dist, home_node, gap = build(lat, lon, nodes, ways, a.radius)
    refs = write_map(a.out, lat, lon, coords, out_ways, parent, dist, home_node)

    reach = sum(1 for p in parent if p != -2)
    size = 32 + 12 * len(coords) + 4 * len(out_ways) + 4 * refs
    print(f"Map nodes : {len(coords)}  ({reach} can reach home, {100 * reach / len(coords):.0f}%)")
    print(f"Ways      : {len(out_ways)}")
    print(f"Home node : #{home_node}, {gap:.0f} m from your home point")
    print(f"Wrote {a.out}: {size / 1024:.0f} KB  (watch RAM needed ~{(16 * len(coords) + 16 * len(out_ways) + 4 * refs) / 1024:.0f} KB)")
    if gap > 100:
        print("WARNING: nearest walkable road is far from home - check the coordinates.")
    if size > 3_000_000:
        print("WARNING: large map. Use a smaller --radius if the watch cannot load it.")


if __name__ == "__main__":
    main()
