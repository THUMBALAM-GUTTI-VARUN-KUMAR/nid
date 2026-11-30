import time, urllib.request, json

time.sleep(4)
r = urllib.request.urlopen("http://localhost:8080/api/telemetry", timeout=5)
t = json.loads(r.read())
print("FPS    :", t["fps"])
print("Status :", t["status"])
print("Frame  :", t["frame_id"])
print("Inliers:", t["inliers"])
print("Features:", t["total_features"])

