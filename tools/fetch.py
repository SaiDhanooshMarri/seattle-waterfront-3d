"""Download the raw public data for one area, once, into data/raw (cached: existing files are never fetched again).
Usage: python tools/fetch.py [data/area.json]
Sources: OpenStreetMap through the Overpass API (ODbL 1.0), USGS 3DEP elevation (public domain)."""
import json, math, os, sys, time, urllib.parse, urllib.request
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); RAW = os.path.join(ROOT, 'data', 'raw')
UA = {'User-Agent': 'city-world-scene-builder/1.0'}

def get(name, url, data=None):
    p = os.path.join(RAW, name)
    if os.path.exists(p): print('cached', name); return p
    for k in range(4):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, data=data, headers=UA), timeout=170) as r: b = r.read()
            break
        except Exception as e: print('retry', name, e); time.sleep(12)
    else: raise SystemExit('could not fetch ' + name)
    open(p + '.part', 'wb').write(b); os.replace(p + '.part', p); print('saved', name, len(b)); time.sleep(2); return p

def box(a, half):
    dlat = half / 111200; dlon = half / (111320 * math.cos(math.radians(a['lat']))); return a['lat'] - dlat, a['lon'] - dlon, a['lat'] + dlat, a['lon'] + dlon

def dem(name, b, px):
    q = urllib.parse.urlencode(dict(bbox=f'{b[1]},{b[0]},{b[3]},{b[2]}', bboxSR=4326, imageSR=4326, size=f'{px[0]},{px[1]}', format='tiff', pixelType='F32', interpolation='RSP_BilinearInterpolation', f='image'))
    get(name, 'https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage?' + q)

if __name__ == '__main__':
    a = json.load(open(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'data', 'area.json')))
    os.makedirs(RAW, exist_ok=True); n = a['name']; b = box(a, a['context'])
    s = ','.join(f'{v:.6f}' for v in b)
    q = f'[out:json][timeout:160];(nwr["building"]({s});nwr["building:part"]({s});way["highway"]({s});nwr["man_made"]({s});way["natural"]({s});rel["natural"="water"]({s});nwr["leisure"]({s});nwr["landuse"]({s});nwr["amenity"~"bench|waste_basket|bicycle_parking|parking|fountain"]({s});node["highway"]({s});node["natural"="tree"]({s});node["emergency"="fire_hydrant"]({s});node["barrier"]({s});way["barrier"]({s});way["railway"]({s}););out body geom;'
    get(f'{n}_osm.json', 'https://overpass-api.de/api/interpreter', urllib.parse.urlencode({'data': q}).encode())
    bn = box(a, a['near']); dem(f'{n}_dem_near.tif', bn, (1000, 1000)); dem(f'{n}_dem_ctx.tif', b, (800, 800))
    if a.get('horizon'): dem(f'{n}_dem_horizon.tif', a['horizon'], (1200, 900))
    json.dump({'near': bn, 'ctx': b}, open(os.path.join(RAW, f'{n}_bounds.json'), 'w'))
