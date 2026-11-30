import urllib.request

base = "http://localhost:8080"
streams = ["/stream/camera", "/stream/trajectory", "/stream/occupancy", "/stream/composite"]

print("=== STREAM CHECK ===")
for s in streams:
    try:
        r = urllib.request.urlopen(base + s, timeout=4)
        data = r.read(512)
        has_jpeg = b"\xff\xd8\xff" in data
        print(f"  {s:30s}  bytes={len(data)}  JPEG_data={has_jpeg}  content-type={r.headers.get('Content-Type')}")
    except Exception as e:
        print(f"  {s:30s}  ERROR: {e}")

# Check missing /api/survivors route
print()
print("=== MISSING ROUTES ===")
missing = ["/api/survivors"]
for m in missing:
    try:
        r = urllib.request.urlopen(base + m, timeout=4)
        print(f"  {m}  -> {r.status}")
    except Exception as e:
        print(f"  {m}  -> ERROR: {e}  (MISSING - needs to be added)")

