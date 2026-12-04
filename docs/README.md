# Documents
Overview of what's stored in this folder.

## Contents
- **contracts**: Signed agreements and contract documents related to the project.
- **instructions**: Setup instructions and guides (see below).
- **presentations**: Google Slides used for project presentations and demos.
- **standup-protocol**: Notes and summaries from standup meetings.
- **templates**: Standard templates used across the project, including the project paper template and project plan template.

The measured perception results for the report (latency, accuracy, pipeline timing, training) are
not here but in [`local_data/results/RESULTS.md`](../local_data/results/RESULTS.md).

## Instructions

| Guide | When |
|---|---|
| [ROS2_pipeline.md](instructions/ROS2_pipeline.md) | Overview of the ROS 2 system and the one-time setup of a vision computer |
| [Perception_startup.md](instructions/Perception_startup.md) | Live perception on a laptop on the robot WiFi (incl. the one-time Windows/WSL setup) |
| [Perception_on_PC_Zenoh.md](instructions/Perception_on_PC_Zenoh.md) | Live perception on the Eskilstuna PC over the VPN and the Zenoh bridge |
| [ROS2_video_test_quickstart.md](instructions/ROS2_video_test_quickstart.md) | The perception on a recorded video, without the robot |
| [Isaac_TensorRT10_Blackwell.md](instructions/Isaac_TensorRT10_Blackwell.md) | Building the Isaac helper image for RTX 50xx GPUs (the Eskilstuna PC) |
| [Robot_connection.md](instructions/Robot_connection.md) | Connecting a computer to the G1 by cable |
| [Teleoperation.md](instructions/Teleoperation.md) | Teleoperating the G1 with a Meta Quest 3 (xr_teleoperate) |
| [Computer_connection.md](instructions/Computer_connection.md) | Reaching the old lab Linux machine `rosdev-15` from Windows (may be obsolete) |
