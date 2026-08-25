# Privacy guidance

The published repository excludes local Git history, credentials, tokens,
editor/agent state, caches, logs, and machine-specific absolute paths.

Robot debugging artifacts can be sensitive even when source code is not.
Before opening an issue or committing a capture, inspect it for:

- home floor plans and precise room layouts;
- camera images, audio, people, addresses, or location data;
- Wi-Fi credentials, access tokens, device serial numbers, and MAC addresses;
- ROS bags, diagnostics, crash dumps, and MCU serial logs;
- private boundary traces and post-clean inspection heatmaps.

Use synthetic/reconstructed examples for public bug reports. The default
`.gitignore` excludes `captures/`, `rosbags/`, `private_maps/`, and common ROS bag
formats, but contributors remain responsible for reviewing every upload.

