# Data Directory

Place test indoor video files in this directory.

## Supported Formats
- `.mp4`, `.avi`, `.mov`, `.mkv`
- Image sequence folders (JPEG / PNG)

## Generating a Synthetic Test Sequence
If you don't have an indoor drone video on this laptop right away, you can generate a realistic 3D textured hallway sequence for testing by running:
```bash
python scripts/generate_sample_video.py --output data/indoor_test.mp4 --frames 180
```

## Critical Notice on Scale in Monocular Video
Monocular camera vision inherently suffers from **scale ambiguity**:
1. Without an external metric sensor (e.g. IMU accelerometer integration, stereo baseline, or ultrasonic / LiDAR altitude), the recovered trajectory translation vectors have arbitrary unit length.
2. The coordinate output in `trajectory_output.csv` represents normalized, relative camera displacement, not absolute real-world meters.
3. True 2D occupancy mapping requires metric depth or stereo/sensor fusion (addressed in Phase 3 & 4).
