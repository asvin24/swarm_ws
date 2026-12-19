# Language-Guided Target Search with a Decentralised Drone Swarm: Research Plan

**Status:** draft for team discussion. Nothing in this plan has been built yet. The message definitions in section 5 are proposals; they are not in the `swarm_ws` repository.
**Target venue:** IEEE RA-L in May 2027 (submissions are accepted all year). Fallback: ICRA 2028, whose deadline is probably mid-September 2027. IROS 2027 (listed deadline 1 March 2027) is dropped, because hardware work starts only in January.

---

## How to read this document

| If you are... | Read |
|---|---|
| New to the project | Sections 1, 2 (only the topics you don't know), and your vertical in section 9 |
| Choosing a vertical | Section 9, then the "What to learn" list for that vertical |
| About to write code | Sections 4, 5 and 6 |
| Planning experiments | Sections 7 and 8 |
| Anyone | Section 10 (Jetson onboarding) and section 11 (timeline) |

Section 2 explains every technical term used later. Each entry says **what it is**, **why this project needs it**, **what you need to learn** and **where to start**. You do not need to learn everything: section 9 lists what each vertical needs.

---

## Contents

1. [The project in one page](#1-the-project-in-one-page)
2. [Background primer: every term explained](#2-background-primer-every-term-explained)
3. [Problem and research gap](#3-problem-and-research-gap)
4. [System architecture](#4-system-architecture)
5. [Interfaces between components](#5-interfaces-between-components)
6. [How the algorithms work](#6-how-the-algorithms-work)
7. [Simulation strategy](#7-simulation-strategy)
8. [Evaluation plan](#8-evaluation-plan)
9. [The four verticals](#9-the-four-verticals)
10. [Jetson Orin Nano onboarding (everyone)](#10-jetson-orin-nano-onboarding-everyone)
11. [Timeline and decision points](#11-timeline-and-decision-points)
12. [Risks](#12-risks)
13. [Open decisions](#13-open-decisions)
14. [Reading list](#14-reading-list)

---

## 1. The project in one page

**What we are building.** Two or more indoor drones, each carrying a Jetson Orin Nano computer, an Intel RealSense D435i depth camera and a downward rangefinder. There is no LiDAR. An operator gives one drone a command such as:

> "Find the red bag beside the wooden desk near the window."

The room contains several bags and several desks, so the command is **ambiguous** until the drones have looked closely. The drones must:

1. split up the unexplored rooms between them,
2. detect objects and estimate where they are in 3D,
3. check which bag actually is red and actually is beside a wooden desk,
4. fly closer to look again when they are unsure,
5. share what they have seen with each other over a weak wireless link,
6. agree on which object is the target, and fly to it.

There is **no central computer** during the mission. Each drone makes its own decisions from what it sees and what the others send it.

**What is new (our research claim).**

> A swarm of drones, with all decisions made onboard and no central planner, can resolve ambiguous relational commands among distractor objects. It does this by sharing compact object evidence and bidding for the 3D viewpoints, including height, that best reduce uncertainty about the target.

The main accomplishment is the **real, decentralised multi-drone system**. The technical idea is **information-gain bidding for 3D viewpoints**. Searching for relational targets with several robots is *not* new by itself: CoRelNav does it with ground robots (section 3.2). Section 3.3 explains why using drones changes the problem.

**What we already have.** The `swarm_ws` repository already provides decentralised drones (one script per drone), messages the drones exchange, frontier exploration where drones claim areas so they don't duplicate work, a simulation with ArduPilot SITL and Gazebo, and safety features (manual override, separation checks). The new work builds on these.

**What is missing.** Indoor positioning without GPS, the depth camera pipeline, object detection, the 3D object map ("scene graph"), the language parser, the belief and bidding logic for the target, mesh networking, and drone frames that carry the new hardware.

---

## 2. Background primer: every term explained

Each entry follows the same pattern:

- **What it is**: a plain explanation.
- **In this project**: where it appears.
- **Learn**: what you need to know to work with it.
- **Start here**: the best first resources.

### 2.1 ROS 2 (Robot Operating System 2)

**What it is.** Not an operating system, but a framework for writing robot software as many small programs ("nodes") that talk to each other. Nodes send **messages** on named channels called **topics**. One node *publishes* to a topic, and any number of nodes *subscribe* to it. Message formats are defined in `.msg` files, for example a message holding a position and a timestamp.

**Quality of Service (QoS)** settings control how messages are delivered:
- *Reliable* (resend lost messages) or *best effort* (drop them; good for frequent sensor data where only the newest matters).
- *Transient-local* durability means a subscriber that joins late still gets the last message. We use it for the mission query, so a drone that missed it still receives it.

**In this project.** Everything. Each drone runs ROS 2 Humble on Ubuntu 22.04. The messages drones share live in the `swarm_msgs` package.

**Learn.** Nodes, topics, publishers and subscribers in Python; writing a custom `.msg`; QoS settings; launch files; the command line tools (`ros2 topic list/echo/hz/bw`, `ros2 node list`); `colcon build`.

**Start here.**
- ROS 2 Humble tutorials (do the "Beginner: CLI tools" and "Beginner: Client libraries" sets): https://docs.ros.org/en/humble/Tutorials.html
- Custom messages: https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Custom-ROS2-Interfaces.html
- QoS explained: https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html

### 2.2 ArduPilot, the flight controller, SITL and MAVROS

**What it is.**
- **ArduPilot** is open-source autopilot software. It runs on the **flight controller** (we use a Cube Orange+), a small board that reads the drone's sensors and spins the motors to keep it stable. It handles low-level flying; our code only tells it where to go.
- **GUIDED mode** is the ArduPilot mode where an external computer sends position or velocity targets.
- **EKF3** is ArduPilot's state estimator. It combines sensors (IMU, GPS, compass, external position) into one best guess of position and orientation. Indoors there is no GPS, so EKF3 must be given position from our camera-based odometry instead (section 2.6).
- **SITL** (Software In The Loop) runs the real ArduPilot code on a PC with a simulated drone, so the same missions can be tested without flying.
- **MAVLink** is the protocol the flight controller speaks. **MAVROS** translates MAVLink into ROS 2 topics, so our nodes can read the drone's state and send commands.

**In this project.** All flight. The repository's `drone_api_new.py` wraps MAVROS so mission scripts don't talk to it directly.

**Learn.** Flight modes (GUIDED, LOITER, LAND), arming checks, what EKF3 needs, setting parameters with a ground control station (Mission Planner or QGroundControl), running SITL, the main MAVROS topics.

**Start here.**
- SITL: https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html
- ArduPilot with ROS: https://ardupilot.org/dev/docs/ros.html
- MAVROS: https://github.com/mavlink/mavros
- In our repository: `docs/setup_and_launch.md` and `docs/api.md`.

### 2.3 Our existing codebase (`swarm_ws`)

**What it is.** The current decentralised swarm. The important parts:

| Part | What it does |
|---|---|
| `swarm/swarm/drone_api_new.py` | The drone API: take-off, go to, land, peer messages, safety |
| `mission/decentralised/explore_agent.py` | One drone's exploration loop |
| `mission/decentralised/explore_lib.py` | Map, frontier finding, path planner, claim rules. No ROS code, so it can be unit tested. |
| `swarm_msgs/msg/` | `PeerState` (position, 10 Hz), `ScanFrame` (LiDAR scan), `Claim` (current goal), `Event`, `Health` |
| zenoh bridge | Forwards only `/swarm/*` topics between drones; everything else stays on the drone |

**In this project.** The new system extends these rather than replacing them. In particular, the new target-bidding logic extends the existing `Claim` rules.

**Learn.** Read `README.md`, `mission/decentralised/README.md` and `mission/decentralised/explore.md`, then run the two-drone exploration in simulation.

### 2.4 Occupancy grids and frontier exploration

**What it is.** An **occupancy grid** divides the floor into small squares (cells, here 10 cm). Each cell is *free*, *occupied* (a wall) or *unknown*. Sensor readings update it: a LiDAR beam passing through a cell marks it free; where the beam hits something is occupied.

A **frontier** is the boundary between known free space and unknown space. Flying to frontiers until none remain maps everything reachable. This idea dates back to Yamauchi (1997).

**In this project.** Already implemented in `explore_lib.py` using a 360° 2D LiDAR. Our drones will use the forward-facing depth camera instead (section 6.8), so the map input and the way drones move must change. In the new system, frontiers become one kind of "task" that drones bid on, alongside inspecting candidate objects.

**Learn.** How a grid is updated from range data, how frontiers are found and clustered, A* path planning on a grid.

**Start here.**
- *Probabilistic Robotics* (Thrun, Burgard, Fox), chapter 9 (occupancy grid mapping).
- B. Yamauchi, "A frontier-based approach for autonomous exploration", CIRA 1997.
- A* explained visually: https://www.redblobgames.com/pathfinding/a-star/introduction.html

### 2.5 Market-based task allocation (auctions and bidding)

**What it is.** A way for several robots to divide tasks without a boss. Each robot computes a **cost** or **utility** for each task (for example, how far it must fly), announces a **bid**, and the best bid wins the task. If every robot uses the same rules to settle conflicts, they all reach the same answer without a central computer.

**In this project.** The existing `Claim` message and the `rival_owns()` function in `explore_lib.py` already work this way for frontiers. We extend it so drones can also bid on **viewpoints for inspecting candidate objects**, and so both kinds of task are scored in the same unit: how much a task reduces uncertainty about the target, per metre flown (section 6.5).

**Learn.** Single-item auctions, utility functions, deterministic tie-breaking, why decentralised rules must be identical on every drone.

**Start here.**
- M. B. Dias, R. Zlot, N. Kalra, A. Stentz, "Market-based multirobot coordination: a survey and analysis", Proceedings of the IEEE, 2006.
- B. Gerkey, M. Matarić, "A formal analysis and taxonomy of task allocation in multi-robot systems", IJRR, 2004.

### 2.6 Visual-inertial odometry (VIO) and flying without GPS

**What it is.** **Odometry** estimates how far and in which direction a robot has moved. **Visual-inertial odometry** does this by tracking features (corners, edges) between camera frames, combined with an **IMU** (accelerometer + gyroscope). The D435i has two infrared cameras (a stereo pair) and an IMU, which together are enough for VIO.

VIO **drifts**: small errors add up, so after a few minutes the estimate may be tens of centimetres off. **SLAM** (Simultaneous Localisation And Mapping) reduces drift by recognising places it has seen before ("loop closure").

**AprilTags** are printed square markers, like simple QR codes, whose exact position a camera can measure. Placing a few at known positions in each room lets drones correct drift and agree on a shared coordinate frame.

**In this project.** Indoors there is no GPS, so **VIO is how each drone knows where it is**. Its output goes to ArduPilot's EKF3 as an external position source. Two drones must also agree on a shared world frame, otherwise objects seen by both appear in different places. This is the **largest hardware risk** in the project.

We plan to use NVIDIA's **Isaac ROS Visual SLAM** (GPU-accelerated, runs on the Jetson).

**Learn.** Coordinate frames and transforms (ROS `tf2`), what drift is and how to measure it, how ArduPilot accepts external position (`VISION_POSITION_ESTIMATE` / odometry via MAVROS) and the EKF source parameters, camera-IMU calibration, AprilTag detection.

**Start here.**
- ArduPilot non-GPS navigation: https://ardupilot.org/copter/docs/common-non-gps-navigation-landing-page.html
- ArduPilot EKF source selection: https://ardupilot.org/copter/docs/common-ekf-sources.html
- Isaac ROS Visual SLAM: https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/index.html
- D. Scaramuzza, F. Fraundorfer, "Visual Odometry" tutorial, IEEE Robotics & Automation Magazine, 2011 (two parts).
- ROS 2 tf2 tutorials: https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Tf2-Main.html
- AprilTag: https://april.eecs.umich.edu/software/apriltag

### 2.7 RGB-D cameras, depth images and point clouds

**What it is.**
- An **RGB-D camera** gives a normal colour image (RGB) plus a **depth image** in which each pixel holds the distance to the surface. The D435i measures depth with two infrared cameras (stereo).
- **Aligned depth** means the depth image has been reprojected so each depth pixel matches the colour pixel at the same position.
- **Camera intrinsics** (focal length, image centre) describe how 3D points map to pixels. Using them in reverse, a pixel plus its depth gives a 3D point. This is called **back-projection** or **deprojection**.
- A **point cloud** is a set of 3D points, for example all back-projected pixels inside one detected object.
- Depth from stereo is noisy at long range, on shiny or dark surfaces and at object edges. The D435i works best within about 3 m, and cannot measure objects that are very close.
- The **infrared projector** (emitter) casts a dot pattern that helps depth on plain surfaces such as white walls. The same dots can disturb VIO, which uses the same infrared cameras. The usual fix is to switch the projector on and off on alternate frames: depth uses the "on" frames and VIO the "off" frames.

**In this project.** Turning a 2D detection (a box in the image) into a 3D object position and size is the core of "point cloud grounding".

**Learn.** The pinhole camera model, deprojection, `realsense-ros` topics, filtering depth (remove far points, outliers), clustering points (DBSCAN), fitting a 3D box to points.

**Start here.**
- OpenCV camera calibration tutorial (explains the pinhole model): https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html
- RealSense projection guide: https://github.com/IntelRealSense/librealsense/wiki/Projection-in-RealSense-SDK-2.0
- realsense-ros: https://github.com/IntelRealSense/realsense-ros
- Open3D (point clouds, clustering, bounding boxes): https://www.open3d.org/docs/release/

### 2.8 Open-vocabulary object detection

**What it is.** A normal detector (such as standard YOLO) only finds a fixed list of classes it was trained on. An **open-vocabulary** detector takes the class names as text at run time ("bag", "desk", "window") and finds them, even classes it wasn't specifically trained for. It outputs **bounding boxes** (rectangles in the image), class labels and confidence scores.

- **YOLO-World**: a fast open-vocabulary detector.
- **NanoOWL**: NVIDIA's Jetson-optimised version of the OWL-ViT detector.
- **NanoSAM**: a Jetson-optimised version of Segment Anything, which turns a box into a pixel-accurate **mask**. We currently plan *not* to use it, and to use depth clustering instead (section 6.2), unless benchmarks show it is cheap enough.

**In this project.** Runs on each drone's Jetson to find candidate objects (bags, desks) at about 5 Hz.

**Learn.** What boxes, scores and non-maximum suppression are; how to set the text vocabulary; exporting a model to ONNX and TensorRT (section 2.15); measuring speed and accuracy.

**Start here.**
- YOLO-World paper: https://arxiv.org/abs/2401.17270
- Ultralytics YOLO-World docs: https://docs.ultralytics.com/models/yolo-world/
- NanoOWL: https://github.com/NVIDIA-AI-IOT/nanoowl
- NanoSAM: https://github.com/NVIDIA-AI-IOT/nanosam

### 2.9 CLIP embeddings and cosine similarity

**What it is.** **CLIP** is a model trained on images and their captions. It turns an image into a list of numbers (an **embedding**, here 512 numbers), and turns text into an embedding of the same length. Images and texts with similar meaning get similar embeddings. **Cosine similarity** measures how similar two embeddings are (1 = same direction, 0 = unrelated).

So, to check whether a cropped object is "wooden", compare its image embedding with the text embedding of "a wooden desk". **MobileCLIP** is a smaller, faster CLIP made for phones and edge devices.

CLIP is known to be weak at attributes like colour. We therefore measure **colour directly from pixels** (hue histogram) and use CLIP for materials and textures such as "wooden".

**In this project.** (1) Attribute scores (wooden, metal, …). (2) Matching the same object seen by two drones: similar embeddings suggest the same object. Embeddings are stored as 512 int8 values (512 bytes) to save bandwidth.

**Learn.** What an embedding is, cosine similarity, prompt templates ("a photo of a {attr} {class}"), quantising a vector to int8.

**Start here.**
- CLIP paper: https://arxiv.org/abs/2103.00020
- MobileCLIP code: https://github.com/apple/ml-mobileclip

### 2.10 3D bounding boxes and 3D IoU

**What it is.** A **3D bounding box** is the smallest box enclosing an object in 3D: centre, size and orientation. We use **gravity-aligned** boxes (they may rotate around the vertical axis only), which suit furniture and indoor objects.

**IoU** (Intersection over Union) measures overlap: the volume shared by two boxes divided by the volume they cover together. 1 means identical, 0 means not touching. It is the standard way to decide whether two detections are the same object.

**In this project.** Every object in the scene graph has a 3D box. Boxes are used to compute spatial relations ("beside", "on") and to merge the same object seen by different drones.

**Learn.** Box representations, computing 3D IoU for yaw-rotated boxes (or the simpler axis-aligned version first), fitting a box to a point cloud.

**Start here.**
- Open3D bounding boxes: https://www.open3d.org/docs/release/ (search "OrientedBoundingBox")

### 2.11 3D scene graphs

**What it is.** A **scene graph** describes a scene as **nodes** (objects, each with class, attributes and 3D box) and **edges** (relations between them, such as "bag ON chair" or "desk NEAR window"). A **3D scene graph** places the nodes in 3D space. It is much smaller than a dense map: a room may be millions of points but only a few dozen objects.

**In this project.** Each drone builds its own scene graph from what it sees and merges graph updates from other drones. **Only nodes are shared; each drone computes the edges itself** from the boxes (section 5.3). This keeps messages small and every drone's relations consistent.

**Learn.** The graph data structure, data association (deciding whether a new detection is an existing node or a new one), merging graphs from several robots.

**Start here.**
- Armeni et al., "3D Scene Graph: A Structure for Unified Semantics, 3D Space, and Camera", ICCV 2019.
- Hydra (real-time 3D scene graphs): https://arxiv.org/abs/2201.13360
- ConceptGraphs (open-vocabulary scene graphs): https://concept-graphs.github.io/

### 2.12 Referring expressions and spatial predicates

**What it is.** A **referring expression** is a phrase that identifies one specific object, such as "the red bag beside the wooden desk". It has:
- a **target** (the bag),
- **attributes** (red),
- **relations** to **anchor** objects (beside the desk).

A **spatial predicate** is a relation that is true or false geometrically: BESIDE, ON, UNDER, NEAR, BETWEEN, ABOVE, IN. We evaluate them **analytically** from 3D boxes. For example, ON means the bag's bottom is close to the desk's top and their footprints overlap. Each predicate produces a soft score between 0 and 1 rather than a hard yes or no, because boxes are noisy.

**Prepositional attachment ambiguity**: in "the bag beside the desk near the window", is the bag or the desk near the window? We use a fixed rule (attach to the nearest noun, so the desk) and state it in the paper.

**In this project.** The parsed command is turned into a small graph of target, anchors and relations (the "factor graph" or `MissionGraph`). The drones search for objects that fit it.

**Learn.** Definitions of each predicate in box geometry; turning distances into scores with a smooth function (such as a sigmoid); how the 3D referring-expression benchmarks define relations.

**Start here.**
- ScanRefer (3D referring expressions): https://arxiv.org/abs/1912.08830
- Achlioptas et al., "ReferIt3D: Neural Listeners for Fine-Grained 3D Object Identification in Real-World Scenes", ECCV 2020.

### 2.13 Belief, Bayes' rule, entropy and information gain

**What it is.**
- A **belief** is a probability distribution over possibilities. Here: for each candidate bag, the probability that it is the target, plus a "not found yet" possibility for the target being somewhere unexplored.
- **Bayes' rule** updates a belief when new evidence arrives. In practice, each observation multiplies a candidate's score by how well the evidence fits, then the scores are renormalised to sum to 1.
- **Log-odds** is a way to store probabilities that turns these multiplications into additions. It is numerically stable.
- **Entropy** measures how uncertain a belief is. All probability on one candidate means zero entropy (certain). Equal probability on four candidates means 2 bits (very uncertain).
- **Information gain** is the expected drop in entropy from an action, such as flying to a viewpoint. Drones choose actions with high information gain per metre flown.
- **Double counting**: if drone A sends its belief to drone B and B combines it with its own, evidence they both saw gets counted twice and the swarm becomes overconfident. We avoid this by **sharing evidence (objects and observations), not beliefs**. Every drone computes its belief from the same shared evidence (section 5.3).

**In this project.** The heart of the method: deciding which candidate is the target, when to look closer, and when to stop.

**Learn.** Bayes' rule with discrete hypotheses, normalisation, entropy in bits, expected information gain over two outcomes, why double counting happens.

**Start here.**
- *Probabilistic Robotics*, chapter 2 (recursive state estimation).
- D. MacKay, *Information Theory, Inference, and Learning Algorithms* (free online), chapters 2 and 8: http://www.inference.org.uk/itprnn/book.html
- 3Blue1Brown, "Bayes theorem" video on YouTube, for intuition.

### 2.14 Next-best-view (NBV) planning

**What it is.** Choosing **where to place the camera next** to learn the most. For a partly hidden bag, a view from the side may reveal whether it is really beside the desk. NBV planners generate candidate viewpoints, score each one (here by information gain) and choose the best given the travel cost.

**In this project.** When a candidate is uncertain, the drone samples viewpoints around it (or around its anchor desk) **at several heights**, facing the object, and bids for the best one. A higher view can show what is ON a desk; a lower one can show what is UNDER it. The camera faces forward, so **the drone must turn (yaw) to face the object**. The drone API's `goto()` already accepts a heading and a height, but the current explorer keeps its take-off heading and a fixed height. The new work is choosing them safely (sections 6.5 and 6.8).

**Learn.** Viewpoint sampling, visibility checks (is the line of sight blocked in the occupancy map?), combining gain and cost.

**Start here.**
- Bircher et al., "Receding Horizon Next-Best-View Planner for 3D Exploration", ICRA 2016.

### 2.15 TensorRT, ONNX, FP16 and INT8

**What it is.**
- Neural networks are usually trained in PyTorch. **ONNX** is a standard file format for exporting a trained network.
- **TensorRT** is NVIDIA's tool that takes an ONNX model and builds an **engine** optimised for one specific GPU. It fuses operations and picks the fastest kernels. It is typically several times faster than plain PyTorch on a Jetson.
- **FP16** (16-bit numbers) and **INT8** (8-bit integers) are lower-precision formats. They make models faster and smaller with a small loss in accuracy. INT8 needs a **calibration** step with sample images.
- `trtexec` is the command-line tool for building and benchmarking engines.

**In this project.** All neural networks on the drone (detector, CLIP) run as TensorRT engines.

**Learn.** Exporting PyTorch to ONNX, building an engine with `trtexec`, FP16 versus INT8, measuring latency, running an engine from Python.

**Start here.**
- TensorRT documentation: https://docs.nvidia.com/deeplearning/tensorrt/
- ONNX: https://onnx.ai/
- Jetson AI Lab tutorials: https://www.jetson-ai-lab.com/

### 2.16 Small LLMs, quantisation, llama.cpp and constrained decoding

**What it is.**
- An **LLM** (large language model) turns text into text. Small ones (1–2 billion parameters) can run on a Jetson.
- **Quantisation** stores the model's weights with fewer bits (for example 4-bit, "INT4" or "Q4") so it fits in memory and runs faster. **GGUF** is the file format used by llama.cpp for quantised models.
- **llama.cpp** is a lightweight program for running such models on a CPU or GPU.
- **Constrained decoding** (grammars or JSON schemas) forces the model to output only text that fits a given format. Here: valid JSON whose class, attribute and relation fields come from fixed lists. The model cannot invent a relation our system doesn't support.
- **spaCy** is a classical NLP library. Its **dependency parser** identifies grammatical structure (which word modifies which). We use it, with a synonym table ("next to", "by" → BESIDE), as the fallback parser.

**In this project.** Parsing the operator's command into a `MissionGraph` (section 6.1). Parsing runs on the CPU only, so it never slows the GPU work that keeps the drone flying.

**Learn.** Running a GGUF model with llama.cpp, writing a grammar or JSON schema, prompt design, CPU thread limits (`-t`), spaCy basics.

**Start here.**
- llama.cpp: https://github.com/ggml-org/llama.cpp
- llama.cpp grammars: https://github.com/ggml-org/llama.cpp/blob/master/grammars/README.md
- Qwen models: https://huggingface.co/Qwen
- spaCy linguistic features: https://spacy.io/usage/linguistic-features

### 2.17 VLMs and VLAs (and why we don't fly with them)

**What it is.**
- A **VLM** (vision-language model) takes an image and text and answers in text ("Is this bag red? Yes").
- A **VLA** (vision-language-action model) outputs robot **actions** directly from images and text.

**In this project.** Neither is in the flight loop. A VLA decides how to move from the current view. Our problem is which candidate to check, by which drone, and from where, which needs memory across rooms, a probability per candidate and coordination. A VLA would also need drone training data, hide why a viewpoint was chosen, and share the GPU with VIO. **Do not argue that VLAs are simply too slow:** OpenFlyV2 reports 10 Hz onboard an Orin NX. A VLA flying the final approach to a viewpoint is a possible follow-up paper. A large VLM on a laptop appears only in **baseline B3** (the centralised approach we compare against). A VLM policy with no memory is baseline B4.

**Learn.** Only needed for whoever builds the baselines: running a VLM with a quantised runtime, prompting it with an image.

### 2.18 Zenoh and the zenoh bridge

**What it is.** **Zenoh** is a lightweight communication protocol designed for unreliable and constrained networks. The **zenoh ROS 2 bridge** (`zenoh-bridge-ros2dds`) connects ROS 2 systems on different computers. Our configuration forwards **only** `/swarm/*` topics, so heavy local data (camera images, MAVROS) never leaves the drone.

**In this project.** All drone-to-drone messages. New topics must be under `/swarm/` to be shared, and everything else stays local automatically. We use bridge version 1.9.0 on every machine, as the repository docs specify.

**Learn.** How the bridge decides what to forward, how QoS works across it, measuring bandwidth with `ros2 topic bw`.

**Start here.**
- Zenoh docs: https://zenoh.io/docs/
- Bridge: https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds
- In our repository: `docs/setup_and_launch.md` (network and isolated mode sections).

### 2.19 Mesh networking, batman-adv and network emulation

**What it is.**
- In a normal Wi-Fi network, every device talks through one access point (here, a phone hotspot). If a drone flies behind walls, it loses contact.
- In a **mesh network**, devices relay each other's traffic. Drone A can reach drone C through drone B, with no access point at all.
- **batman-adv** is a mesh routing protocol built into the Linux kernel. It makes the whole mesh look like one local network to programs above it, so zenoh works unchanged. It needs Wi-Fi hardware that supports ad-hoc (IBSS) or 802.11s mesh mode, and the kernel module must be available.
- **Multi-hop**: a message passing through one or more relay drones. Each hop adds delay and loss.
- **tc netem** (Linux network emulator) artificially adds delay, packet loss and bandwidth limits to a network interface. It lets us test "50% packet loss" repeatably in simulation.
- **iperf3** measures the throughput between two machines.

**In this project.** The paper claims the system works over weak, lossy links. We need measurements on a real mesh (through walls) and repeatable emulated tests.

**Learn.** IP networking basics (interfaces, IP addresses, subnets, routing), Wi-Fi modes, building and loading a Linux kernel module, `batctl`, `tc netem`, `iperf3`.

**Start here.**
- batman-adv wiki: https://www.open-mesh.org/projects/batman-adv/wiki
- Linux kernel batman-adv docs: https://docs.kernel.org/networking/batman-adv.html
- netem manual: https://man7.org/linux/man-pages/man8/tc-netem.8.html
- iperf3: https://iperf.fr/

### 2.20 Jetson Orin Nano and JetPack

**What it is.** The **Jetson Orin Nano** (8 GB) is NVIDIA's small computer for robots: a 6-core ARM CPU plus an NVIDIA GPU, on one module. Key facts:
- **Memory is shared** between the CPU and GPU. The 8 GB is one pool, so every program competes for it. Memory, not raw compute, is the main limit.
- **JetPack** is NVIDIA's software bundle: the Linux system (called L4T, Ubuntu 22.04 based for JetPack 6), CUDA, TensorRT and more. Ubuntu 22.04 matches our ROS 2 Humble setup.
- **Power modes** (`nvpmodel`) trade speed for power and heat. `jetson_clocks` locks clocks at maximum.
- **`jtop`** (from the `jetson-stats` package) shows CPU, GPU, memory, temperature and power live, like a task manager. `tegrastats` is the built-in text version.
- The board is a **module on a carrier board**. The carrier provides connectors and power input. Developer kit carriers are bulky; smaller third-party carriers suit drones better.

**In this project.** Every drone's onboard computer. Every vertical has Jetson tasks (section 9), and section 10 is a shared onboarding guide.

**Start here.**
- Getting started: https://developer.nvidia.com/embedded/learn/get-started-jetson-orin-nano-devkit
- Jetson AI Lab: https://www.jetson-ai-lab.com/
- jetson-stats (`jtop`): https://github.com/rbonghi/jetson_stats
- jetson-containers (prebuilt Docker images for ML on Jetson): https://github.com/dusty-nv/jetson-containers
- Isaac ROS getting started: https://nvidia-isaac-ros.github.io/getting_started/index.html

### 2.21 Gazebo and simulated sensors

**What it is.** **Gazebo** (we use the Harmonic version) is a robot simulator: physics plus simulated sensors (LiDAR, cameras, depth cameras, IMU). Combined with ArduPilot SITL, it simulates the full drone. Objects and rooms are described in **SDF** files.

**In this project.** All algorithm development and most experiments. Instead of running real detectors on simple rendered images, we use a **simulated detector** that reads the true object positions from Gazebo and adds controlled noise (section 7).

**Learn.** SDF worlds and models, adding sensors, the ROS–Gazebo bridge (`ros_gz_bridge`), getting ground-truth poses.

**Start here.**
- Gazebo Harmonic: https://gazebosim.org/docs/harmonic/getstarted/
- Sensors: https://gazebosim.org/docs/harmonic/sensors/
- ardupilot_gazebo plugin: https://github.com/ArduPilot/ardupilot_gazebo (our fork is listed in the repository README)
- In our repository: `docs/sim_testing.md`.

### 2.22 Evaluation metrics

**What it is.**
- **Success rate (SR):** fraction of runs where the swarm locks onto the correct object.
- **False-positive lock rate:** fraction of runs where it locks onto a distractor. In this task, a confident wrong answer is worse than a slow right one, so this is one of our main metrics.
- **Time to referent:** seconds from the command to locking on the correct object.
- **SPL** (Success weighted by Path Length): rewards success and short paths together. **MSPL** is a multi-agent version. We use the DM3-Nav definition given in section 8.3.
- **Bandwidth:** bytes per second each drone sends, average and peak.

**Start here.**
- Anderson et al., "On Evaluation of Embodied Navigation Agents" (defines SPL): https://arxiv.org/abs/1807.06757
- DM3-Nav (defines MSPL): https://arxiv.org/abs/2604.22014

### 2.23 Drone mechanical design

**What it is.** Making the airframe carry the new hardware safely.
- **Thrust-to-weight ratio:** total maximum motor thrust divided by drone weight. About 2:1 is a common minimum for stable, responsive flight.
- **Centre of gravity (CG):** must be near the centre of the motors, or the drone fights itself and wastes power.
- **Vibration:** motors and propellers shake the frame. Vibration corrupts IMU readings, which hurts both ArduPilot and VIO. **Vibration damping** (soft mounts) isolates sensitive sensors.
- **Thermal design:** the Jetson needs airflow and a heatsink, otherwise it slows itself down ("throttles") when hot.
- **Power:** the Jetson needs a stable supply from the flight battery through a dedicated voltage regulator (**BEC**) rated for its peak draw. A voltage dip can reboot it mid-flight.
- **Sensor placement:** the D435i must see forward without propellers in view; the downward rangefinder needs a clear view of the floor; Wi-Fi antennas need to be away from carbon fibre and power wires.
- **Prop guards:** recommended for indoor flight.

**Start here.**
- ArduPilot vibration damping: https://ardupilot.org/copter/docs/common-vibration-damping.html
- ArduPilot measuring vibration: https://ardupilot.org/copter/docs/common-measuring-vibration.html
- eCalc (estimate thrust, flight time): https://www.ecalc.ch/
- Intel RealSense D400 series datasheet (mounting, field of view, depth range): search "Intel RealSense D400 series product family datasheet".

---

## 3. Problem and research gap

### 3.1 Problem statement

A decentralised swarm of compute- and bandwidth-limited drones (Jetson Orin Nano 8 GB + D435i) must divide and search an unknown multi-room indoor environment to find a target described by an ambiguous, relational natural-language command (for example "the red bag beside the wooden desk near the window"), among several distractor objects (other desks, other bags), with no ground station during the mission.

### 3.2 Closest existing work

| Paper | Drones? | Decentralised? | Relational disambiguation? | Main difference from ours |
|---|---|---|---|---|
| **CoRelNav** (Sep 2026, submitted to ICRA 2027) | No, wheeled robots | Not stated | **Yes** | **Closest on the task.** Extra views when a check returns UNCERTAIN, but no probability over candidates and no communication tests. Perfect object masks and IDs in simulation; one qualitative real example. |
| **CoSeek** (Dec 2026) | No, ground robots | **Yes** | No | Region-level belief under limited communication. Lists active viewpoint selection as future work. |
| **DM3-Nav** (IROS 2026) | No, wheeled robots | **Yes** | No | Robots exchange full 2D multi-layer maps when they meet |
| **GoalSwarm** (Mar 2026) | **Yes** | **Yes** | No | Simulation only; category names only; detector on an external GPU server; about 6.6 MB per uncompressed map sync; assumes perfect odometry and communication |
| **HEROIC** (Sep 2026) | One drone + one legged robot | **Yes** | Limited | Simulation only; robots talk in natural language; needs close views from two positions, but does not plan views by information gain |
| **MR-COGraphs** (Dec 2024) | No drones mentioned | Described as distributed | No | Compact multi-robot scene graphs, about 2.35 KB per merge. Mapping only, no search. |
| **Strader et al.** (2025) | No drones mentioned | Not checked | Yes, from a shared scene graph | Multi-robot scene graph + LLM planning outdoors; no active disambiguation found |
| **ScoutVLA** (Jun 2026) | **Yes**, one | Single drone | No | Moves its viewpoint to answer questions; runs on a ground-station GPU |

Single-robot open-vocabulary scene graphs (ConceptGraphs, Clio, HOV-SG) and graph-based grounding (SceneGraphGrounder, DGSG-Mind) are the background for our map and query matching.

**The gap.** We found no paper that combines several drones, decentralised decisions, and active disambiguation of relational commands among distractors. Among the multi-robot papers above that use drones, none reports real flights. This comes from targeted searches, not a full review, so **do not write "first" in the paper until the week-1 literature search is done.**

**What we must not claim as new:**
- relational multi-robot search with verification views (CoRelNav)
- compact scene-graph sharing (MR-COGraphs)
- decentralised multi-drone semantic search with bidding (GoalSwarm)
- decentralised search with a belief under limited communication (CoSeek)

### 3.3 Why drones change the problem

A reviewer will ask: "Why can't I just run CoRelNav on drones?" Our answer has three parts, and the first must be shown by experiment.

1. **Height changes what can be verified.** A drone can look over a desk to check ON or go lower to check UNDER.
2. **Flight time is short.** Every inspection must be worth its cost, which motivates information gain per metre flown.
3. **Drift and limited payload** make it harder to match objects between drones and to run everything onboard.

**The key experiment is ablation A1 (section 8.1):** the full system with 3D viewpoints against the same system at a fixed height. If 3D viewpoints do not clearly reduce false locks, the drone argument is weak and the paper's angle must change. We therefore run an early version by week 4 (end of January).

### 3.4 Planned contributions

1. **A decentralised multi-drone system** for relational target search, with all decisions onboard 8 GB Jetsons, evaluated in repeated real flights.
2. **3D viewpoint bidding by information gain.** Frontiers and inspection viewpoints compete in one auction, scored in expected bits per metre, to avoid locking onto distractors.
3. **A robustness study** over detector noise and packet loss. CoRelNav names the effect of perception errors as not yet quantified.

Low bandwidth is supporting evidence, not a headline contribution.

### 3.5 Competitor risk

CoRelNav and CoSeek come from the same group at Beijing Institute of Technology. Between them they cover relational verification and limited-communication search, and CoSeek names active viewpoint selection as future work. A combined follow-up is plausible. Check arXiv weekly, and consider posting our paper there as soon as it is submitted, if the venue's rules allow it.

### 3.6 Literature still to check

- **Full literature search, starting now and finished by the end of week 1** (paper lead): multi-robot object search with language, multi-agent active perception, distributed scene graphs. Start from the reference lists of CoRelNav, CoSeek and DM3-Nav.
- Read HEROIC, ScoutVLA and CoSeek in full before citing them. Parts of them were only read as summaries.
- **"VLA-AN":** not found on arXiv in a partial search. Do not cite it without finding the paper. AeroVLA+ (1.17 Hz on a Jetson Orin NX) and AeroWAM (1.3 Hz) may support the point that onboard drone VLAs are slow. However, OpenFlyV2 reports 10 Hz on the same board, so do not claim that all of them are.
- **Dropped:** the claim that quantised VLAs suffer "numerical action drift". We have no source for it.

---

## 4. System architecture

### 4.1 Overview

```
                         Operator types a command to ANY drone
                                         │
                                         ▼
 ┌──────────────────────────── one drone (all drones run the same) ───────────────────────────┐
 │                                                                                            │
 │  Query parser (CPU, once) ──► MissionGraph ──────────────────────────────► /swarm/global/  │
 │                                                                              mission_graph │
 │                                                                                            │
 │  D435i ──► VIO (GPU) ──► pose ──► ArduPilot EKF3 (flight)                                  │
 │    │                       │                                                               │
 │    └─► Detector (GPU, ~5 Hz) ──► 3D grounding (depth → box) ──► Detections (local only)    │
 │                                                    │                                       │
 │                                                    ▼                                       │
 │  D435i depth ──► Local map ──► Frontiers    Scene graph  ◄──── peers' SceneGraphDiff       │
 │                                    │            │      ──────► own SceneGraphDiff          │
 │                                    │            ▼                                          │
 │                                    │   Predicate engine + belief over candidates           │
 │                                    │            │      ──────► BeliefUpdate (info, lock)   │
 │                                    ▼            ▼                                          │
 │                              Task auction: frontiers + inspection viewpoints               │
 │                              (Claim, ViewClaim) ◄──────► peers' claims                     │
 │                                         │                                                  │
 │                                         ▼                                                  │
 │                         Planner (path + heading) ──► drone API ──► MAVROS ──► ArduPilot    │
 └────────────────────────────────────────────────────────────────────────────────────────────┘
          Only /swarm/* crosses the zenoh bridge (Wi-Fi now, batman-adv mesh later)
```

### 4.2 What runs where

There is no ground station in the loop. A laptop may run the dashboard and logging, but only as a passive listener.

| Component | Hardware | Rate | Notes |
|---|---|---|---|
| VIO (Isaac ROS Visual SLAM) | Jetson GPU | 30 Hz | Flight-critical. Nothing may slow it down. |
| Flight control | Cube Orange+ (ArduPilot) | n/a | Unchanged |
| Open-vocabulary detector | Jetson GPU (TensorRT) | ~5 Hz | Text vocabulary fixed per query |
| Attribute scoring (colour from pixels, MobileCLIP for materials) | Jetson GPU / CPU | ~5 Hz, only for candidate classes | |
| 3D grounding (depth inside box → points → box) | Jetson CPU | ~5 Hz | |
| Local 3D map from depth, and the 2D slice for planning | Jetson (CPU or GPU, to be decided) | to be measured | Flight-critical: the only obstacle sensing |
| Height hold input | Downward rangefinder → flight controller | n/a | See section 6.8 |
| Scene graph, predicates, belief | Jetson CPU (Python first) | event-driven, ~1–5 Hz | Port to C++ only if profiling shows a need |
| Occupancy map, frontiers, planner, auction | Jetson CPU | 10 Hz loop, replan ~every 1.5 s | Existing code, extended |
| Query parser (llama.cpp + spaCy fallback) | Jetson CPU only, 2 threads, low priority | once per command | Never uses the GPU |
| Dashboard and logging | Laptop | passive | Not required for the mission |

### 4.3 Resource budget (estimates, to be measured in week 5)

| Item | Estimated memory |
|---|---|
| Ubuntu, ROS 2, MAVROS, zenoh bridge, RealSense driver | 1.5–2 GB |
| VIO | 0.5–1 GB |
| Detector + MobileCLIP (TensorRT) | 0.3–0.8 GB |
| Scene graph, planner, belief | < 0.5 GB |
| Local 3D map | not yet estimated; measure |
| Query parser while running (1.5B INT4) | ~1 GB, briefly |
| **Total** | **~3–4.5 GB of 8 GB, plus ~1 GB during a parse** |

| Link | Estimated traffic per drone |
|---|---|
| Existing `/swarm/*` traffic (state, scans, claims) | measure |
| Scene graph diffs + snapshots, belief, view claims | a few KB/s; budget ≤ 25 KB/s |

---

## 5. Interfaces between components

These are **proposals**. Fixing them in week 1 lets every vertical work in parallel. In particular, the simulated detector and the real perception pipeline publish the **same** `Detections` message, so the swarm logic cannot tell them apart.

### 5.1 Topics

| Topic | Message | Shared between drones? | QoS | Rate |
|---|---|---|---|---|
| `/swarm/global/mission_graph` | `MissionGraph` | yes | reliable, transient-local | on command |
| `/<drone>/local/detections` | `Detections` | **no** | best effort | ~5 Hz |
| `/swarm/<drone>/graph` | `SceneGraphDiff` | yes | best effort (snapshots repair losses) | 1–2 Hz |
| `/swarm/<drone>/belief` | `BeliefUpdate` | yes | best effort | ~1 Hz and on lock |
| `/swarm/<drone>/view_claim` | `ViewClaim` | yes | same as existing `Claim` | ~2 Hz and on change |
| Existing: `/swarm/<drone>/state`, `/scan`, `/claim`, `/event`, `/health` | unchanged | yes | unchanged | unchanged |

The zenoh bridge already forwards everything under `/swarm/`, so `/swarm/global/...` needs no bridge change. `ScanFrame` also stays as it is: its angle fields can describe an 87° scan made from depth (section 6.8). Topics under `/<drone>/local/` are never forwarded.

### 5.2 Proposed messages

The style follows the existing `swarm_msgs` messages: a header, the sender's `drone_id` and a `seq` counter (gaps in `seq` mean lost packets).

**`QueryRef.msg`**: identifies a query without needing a leader.

```
# Identifies one query. Ordering: the later issued_at wins; if equal, the lower issuer_id wins.
# Every drone applies the same rule, so all agree on the active query without a leader.
builtin_interfaces/Time issued_at
string issuer_id            # the drone that received and parsed the command
```

This pair replaces the separate "query_id + version" idea. A mid-mission update is simply a newer query. If two drones receive commands at the same time, the ordering rule picks the same winner everywhere.

**`QueryNode.msg`**: one object in the command.

```
string object_class         # detector prompt, e.g. "bag"; must be in the supported vocabulary file
string[] attributes         # e.g. ["red"]; colour words scored from pixels, others with MobileCLIP
```

**`QueryEdge.msg`**: one spatial relation.

```
uint8 subject               # index into MissionGraph.nodes
uint8 relation              # REL_*
uint8 anchor                # index into MissionGraph.nodes
uint8 anchor2               # second anchor for BETWEEN, otherwise NO_NODE

uint8 NO_NODE=255
uint8 REL_NEAR=0
uint8 REL_BESIDE=1
uint8 REL_ON=2
uint8 REL_UNDER=3
uint8 REL_ABOVE=4
uint8 REL_IN=5
uint8 REL_BETWEEN=6
```

**`MissionGraph.msg`**: the parsed command.

```
# Published once per command on /swarm/global/mission_graph (reliable, transient-local).
std_msgs/Header header
QueryRef query
uint8 action                # ACTION_*
string raw_text             # the operator's words, kept for logs
uint8 parser                # PARSER_*: which parser produced this graph
QueryNode[] nodes
QueryEdge[] edges
uint8 target                # index of the node the operator wants found

uint8 ACTION_SEARCH=0
uint8 ACTION_CANCEL=1       # stop searching for this query (drones return to exploring or land)
uint8 PARSER_LLM=0
uint8 PARSER_RULES=1
```

**`Box3D.msg`**: a gravity-aligned 3D box in the shared world frame.

```
float32 cx                  # centre, world frame (ENU, metres)
float32 cy
float32 cz
float32 yaw                 # rotation about the vertical axis (rad)
float32 sx                  # size along the box's own x, y, z (m)
float32 sy
float32 sz
```

**`ObjectObservation.msg`** and **`Detections.msg`**: one camera frame's 3D detections. These stay on the drone.

```
# ObjectObservation.msg: one object in one camera frame
string object_class
float32 class_score         # detector confidence, 0..1
string[] attr_names
float32[] attr_scores       # 0..1, same order as attr_names
Box3D box
float32 range               # m from the camera
float32 view_bearing        # rad, world-frame direction from the object to the camera
int8[] embedding            # MobileCLIP, L2-normalised then scaled to int8; empty if not computed
uint32 n_points             # depth points used (low = unreliable box)
```

```
# Detections.msg: all objects from one frame, on /<drone>/local/detections
std_msgs/Header header      # stamp = image capture time
string drone_id
uint32 seq
uint8 source                # SOURCE_*
float32 cam_x               # camera pose at capture, world frame
float32 cam_y
float32 cam_z
float32 cam_yaw
ObjectObservation[] objects

uint8 SOURCE_REAL=0
uint8 SOURCE_SIM_ORACLE=1   # simulated detector (ground truth + noise)
```

We avoid the name `Detection3D` because `vision_msgs` already has a different message with that name.

**`GraphNode.msg`** and **`SceneGraphDiff.msg`**: shared object evidence.

```
# GraphNode.msg: one object in a drone's scene graph
string node_id              # "<drone_id>/<counter>": unique without coordination
string object_class
float32 class_score         # fused over observations
string[] attr_names
float32[] attr_scores
Box3D box
int8[] embedding            # running mean, int8
uint16 n_obs                # observations fused into this node
uint8 viewed_sectors        # bitmask: which of 8 directions (45° each) it has been seen from
                            # TODO: extend with a height band (section 6.5)
builtin_interfaces/Time last_seen
```

```
# SceneGraphDiff.msg, on /swarm/<drone>/graph at 1-2 Hz
std_msgs/Header header
string drone_id
uint32 seq
bool snapshot               # true = all of this drone's nodes (sent every ~10 s so lost diffs heal)
GraphNode[] nodes           # new or changed nodes since the last message (all of them if snapshot)
string[] removed_ids        # nodes this drone deleted (e.g. merged into another or found spurious)
```

Edges are **not** sent. Every drone computes relations itself from the boxes, so all drones use the same predicate definitions and messages stay small. A rough size: ~650 bytes per node with a 512-byte embedding. A 50-object snapshot every 10 s is about 3–4 KB/s.

**`BeliefUpdate.msg`**: what a drone currently believes. Used for display and for locking.

```
# BeliefUpdate.msg, on /swarm/<drone>/belief at ~1 Hz and immediately on lock
std_msgs/Header header
string drone_id
uint32 seq
QueryRef query              # the query this belief is about
uint8 state                 # STATE_*
string[] candidate_ids      # graph node ids of target candidates
float32[] probs             # same order; the remainder is "not found yet"
float32 p_not_found
float32 entropy_bits
string locked_id            # set when state == STATE_LOCKED

uint8 STATE_EXPLORE=0
uint8 STATE_INSPECT=1
uint8 STATE_LOCKED=2
uint8 STATE_GOING_TO_TARGET=3
```

Drones **never fuse each other's `probs` into their own belief**, because that would count the same evidence twice. Each drone computes its belief from the shared graph. `BeliefUpdate` exists for the dashboard, for logs, and for the lock rule (section 6.6).

**`ViewClaim.msg`**: a bid for an inspection viewpoint, the counterpart of the existing `Claim` for frontiers.

```
# ViewClaim.msg, on /swarm/<drone>/view_claim at ~2 Hz and on change
std_msgs/Header header
string drone_id
uint32 seq
QueryRef query
bool has_claim
string candidate_id         # node being checked
string anchor_id            # anchor whose relation is being checked ("" if checking attributes only)
float32 view_x              # chosen viewpoint, world frame
float32 view_y
float32 view_z
float32 view_yaw            # heading to face the object
float32 expected_gain_bits  # expected entropy reduction
float32 cost                # sender's path length to the viewpoint (m)
float32 committed_for       # s since the sender chose this viewpoint
```

### 5.3 Design rules

1. **Share evidence, not beliefs.** Objects and observations travel; probabilities are recomputed locally.
2. **Shared graph, local edges.** Only nodes cross the network. Relations are always computed locally from boxes.
3. **No leader.** Node ids are prefixed with the drone id. Queries are ordered by `(issued_at, issuer_id)`. Conflicts use deterministic rules like the existing `rival_owns()`.
4. **Loss tolerant.** Best-effort diffs plus periodic snapshots. A drone that misses messages catches up within one snapshot period.
5. **Sim and real look identical.** The simulated detector and the real pipeline publish the same `Detections` message.
6. **Heavy data stays local.** Images, depth and point clouds never leave the drone.

---

## 6. How the algorithms work

### 6.1 Query parsing

1. The operator sends text to any drone (the "receiving drone").
2. llama.cpp runs a ~1.5B instruction model at INT4 **on the CPU only** (`-ngl 0`), limited to 2 threads, pinned to specific cores and at low priority (`nice 19`), so VIO and ROS keep their CPU time.
3. A grammar or JSON schema limits the output to valid JSON whose classes, attributes and relations come from the supported lists.
4. The output is validated. If it fails, the spaCy parser with a synonym table tries. If both fail, the command is rejected and the operator is asked to rephrase. **A mission never starts on a partial parse.**
5. Prepositional phrases attach to the nearest noun ("near the window" describes the desk).
6. The `MissionGraph` is published with a new `QueryRef`. During a mid-mission parse (expected 10–20 s), drones keep working on the old query.

**Parser evaluation:** 50–100 test commands covering synonyms, nested clauses, ambiguous phrasing and malformed input. Report exact-match accuracy, node and edge F1, latency, and the rejection rate on malformed inputs (where rejecting counts as correct).

### 6.2 Perception and 3D grounding

For each camera frame (~5 Hz):
1. Run the detector with the vocabulary of the current query (target class + anchor classes).
2. For each box, take the aligned depth pixels inside it, remove invalid and far points, back-project them to 3D, and transform to the world frame using the VIO pose at capture time.
3. Cluster the points (DBSCAN) and keep the main cluster, which removes background visible inside the box. Fit a gravity-aligned box.
4. Score attributes. Colour comes from a hue histogram of the cluster's pixels. Materials such as "wooden" come from MobileCLIP similarity with text prompts.
5. Compute the MobileCLIP embedding of the crop (int8).
6. Publish `Detections`.

### 6.3 Scene graph and merging

- **Data association (own detections):** a detection joins an existing node if the class matches, the 3D IoU or centre distance passes a threshold, and the embeddings are similar. Otherwise it creates a new node.
- **Merging peers' nodes:** the same test, applied to nodes in incoming `SceneGraphDiff` messages. Merged nodes are grouped (union-find), and each group is represented by its smallest node id. Every drone applies identical rules, so groups agree across drones.
- **Viewpoint coverage:** each node records which of 8 directions it has been seen from (`viewed_sectors`). This feeds the inspection logic.

### 6.4 Predicates and belief

For each candidate `c` of the target class:

```
score(c) = P(class) × P(attributes)
           × for each relation in the query:  best over anchors a of  P(anchor a fits) × P(relation(c, a))
```

- Predicate scores are soft (0–1), computed from box geometry. For example, BESIDE uses horizontal gap and vertical overlap; ON uses the vertical gap between the bottom of `c` and the top of `a` plus footprint overlap; BETWEEN uses whether `c` lies near the segment joining two anchors.
- The scores are normalised into probabilities, together with a **"not found yet"** hypothesis whose weight shrinks as more of the area is explored.
- Entropy is computed from these probabilities.
- Observation quality depends on distance and viewing angle: a close, frontal view counts for more than a distant, oblique one.

### 6.5 Task auction: frontiers and inspection viewpoints

Every task is scored in the **same unit: expected reduction in target uncertainty (bits) per metre flown.**

- **Frontier task:** valuable when "not found yet" is likely and the frontier opens up a lot of new area.
- **Inspection task:** for each uncertain candidate, sample **3D viewpoints** around the candidate or its anchor: several directions at several heights. Keep those at a sensible distance, with a clear line of sight, facing the object, and not repeating a view already taken. Estimate the expected entropy drop if the uncertain factor is confirmed or rejected, weighted by its current probability.
- Each drone picks the best task, announces it with `Claim` (frontier) or `ViewClaim` (viewpoint), and settles conflicts with the same deterministic rules as the existing `rival_owns()`: much better cost wins, then earlier commitment, then lower drone id.
- **Turning counts as cost.** Add the time spent turning to the cost of every task. Otherwise a nearby target behind the drone looks cheaper than it is.
- **New planner behaviour:** choosing the heading, and changing height during inspection.

**Height changes need care, because the existing code assumes fixed heights:**
- Each drone currently flies at its own height, which helps keep drones apart. Once heights vary, drones must keep their **horizontal** separation whatever their heights, and must never fly above or below each other, because of propeller downwash.
- The planner's map is a single 2D layer, but a desk blocks some heights and not others. Section 6.8 explains how the local 3D map is turned into a safe 2D layer.
- A 2D map cannot tell whether a desk blocks the view at a given height. Use the local 3D map and the 3D boxes of known objects for the line-of-sight check.
- Set minimum and maximum heights from flight tests (ground effect, ceiling clearance).
- The camera is fixed to the frame, so its tilt decides what is visible from each height. Choose the tilt with Mech design.
- `viewed_sectors` in `GraphNode` records direction only. Add a height band to it, so that a high and a low view from the same side count as different views.

### 6.6 Locking and going to the target

- A drone **locks** when the top candidate's probability is at least `τ_lock` and beats the second by a margin.
- It publishes `BeliefUpdate` with `STATE_LOCKED`. Other drones check against their own belief. Since their graphs are nearly identical, they should agree, and disagreement is logged as a metric.
- The drone closest to the target flies to a safe point facing it. The others stop or return.

### 6.7 What stays unchanged

Manual override, landing behaviour and the give-way rules from the existing code stay as they are. The separation checks stay too, but must be reviewed and retested for changing heights (sections 6.5 and 6.8). Semantic logic never overrides safety logic.

### 6.8 Sensing and movement without LiDAR

**Sensors:** the D435i (forward-facing) and a 1D downward rangefinder. There are no side or rear sensors. Horizontally, the drone sees about 87° ahead and is blind everywhere else.

**The movement rule: only move into space the camera has recently seen as free.**

| Situation | Movement |
|---|---|
| Exploring, or going to a new place | Turn to face the path, then fly forward |
| Inspecting a candidate | Fly forward to the viewpoint, stop, then turn to face the object |
| Moving sideways while facing an object | Later option, only through space already mapped as free, and only if inspections prove too slow |
| Space not seen, or seen too long ago | Stop, turn and look first |
| Teammate nearby, or its position is out of date | No sideways or backward movement |

Turn slowly, because fast turns on the spot are hard on VIO. Find the safe turn rate in bench tests. Prefer gentle curves to stopping at every corner.

**From depth to the exploration map:**
1. Build a small local 3D map from depth and the VIO pose.
2. Flatten it into a 2D layer. If anything occupies the allowed flight height range at a spot, mark that spot as blocked. This keeps drones from flying over furniture.
3. Feed the existing frontier code with a "virtual scan" of about 87° made from this layer, and share it as `ScanFrame`.
4. **Holes in the depth image are unknown, never free.** In `ScanFrame`, send them as `0` (invalid), not `65535` (no return, treated as free). Getting this wrong could make the planner fly into a white wall.

**Teammates.** Drones mostly cannot see each other, so they rely on shared positions, which drift and can be lost. Use a larger separation than the LiDAR version, and keep drones in different areas where possible.

**Downward rangefinder.** It measures the distance to whatever is below. Over a desk the reading drops suddenly, and the drone may climb if this is treated as the floor. Set how ArduPilot uses it, then test a slow pass over a desk. Avoid flying over furniture in the first flights.

**If the camera fails.** Losing VIO also means losing obstacle sensing. The response must be to stop and then land, without needing a camera-based position. Test it before any free flight.

---

## 7. Simulation strategy

**Use Gazebo, not Isaac Sim, for the swarm experiments.** The existing ArduPilot SITL + Gazebo setup works, and switching would cost weeks.

**The simulated detector ("oracle with noise")** is the key tool:
- It reads the true poses and sizes of objects from Gazebo.
- It "detects" objects inside the drone's simulated camera field of view and within range, if the line of sight is clear. **The line-of-sight check must be 3D**, so a desk top hides a bag beneath it from above. Without this, the fixed-height versus 3D experiment means nothing.
- It adds controlled errors: missed detections, false positives, box position and size noise growing with distance, attribute score noise growing with viewing angle, occasional wrong classes.
- It publishes the same `Detections` message as the real pipeline.

**Why this is useful for the paper:** detector quality becomes a variable we can sweep (good, average, poor) independently of packet loss. A real detector cannot do that. The noise levels are later **calibrated** against the real pipeline's measured errors, so the simulation results stay realistic.

**Worlds:** multi-room indoor worlds with 2–4 distractor bags and desks per scene, varied layouts, and doors between rooms. Include objects on, under and behind furniture, as well as scenes where height should *not* matter, so the comparison is fair. Objects use textured models.

**Simulated depth sensing:** give Gazebo's LiDAR sensor the D435i's view (about 87° × 58°) and a limited range, so it acts as a light depth sensor. Add depth holes on plain walls. Keep the existing 360° LiDAR **in simulation only**, as a reference for how much exploration speed the narrow view costs.

**Scaling:** the simulated detector and depth sensor avoid rendering full camera images, so 3–4 drones should be feasible on a laptop. Check this early.

**Optional later:** Isaac Sim renders or recorded D435i footage, to test the real perception pipeline on realistic images without flying.

---

## 8. Evaluation plan

### 8.1 Baselines and ablations

| # | Method | What it shows | Priority |
|---|---|---|---|
| Full | Our system | | Must |
| **A1** | **Fixed height:** identical, but all viewpoints are at one height | **Whether flying matters. This is the key experiment.** | Must, first |
| B1 | **CoRelNav-style:** YES / NO / UNCERTAIN checks and joint frontier allocation, re-implemented by us because no code release was found | The value of a belief and information-gain viewpoints over the closest method | Must |
| A2 | **No inspection:** drones never fly inspection viewpoints | Active viewing is needed for occluded or badly angled candidates | Must |
| A3 | **No graph sharing:** drones share only poses and frontier claims | Sharing evidence speeds up search and resolves ambiguity faster | Must |
| A4 | **Category only:** finds "red bag" but ignores the relation | Relations prevent locking onto distractor red bags | Must |
| B2 | **Dense-map sharing**, as in DM3-Nav: drones exchange full semantic maps | How dense maps and compact graphs compare as the link gets worse | Should |
| B3 | **Centralised VLM:** drones stream compressed keyframes to a large VLM on a laptop | Where centralised streaming breaks down. Present a **sweep**, not a single "it fails" result. | Should |
| B4 | **Memoryless VLM policy** (simulation only) | The value of persistent 3D memory, and an answer to "why not use a VLM or VLA directly?" | Should |
| R1 | **360° LiDAR reference** (simulation only): same system with the old sensor | What the narrow camera view costs in exploration time | Optional |

Give B1 the same detector and, in one condition, the perfect communication it assumes. Call it "CoRelNav-style" in the paper, since it is our re-implementation.

### 8.2 Variables to sweep

- Viewpoints: fixed height or 3D
- Number of drones: 1, 2, 3–4 (simulation)
- Packet loss: 0%, 20%, 50% (`tc netem`), plus bandwidth caps
- Detector quality: good, average, poor (simulated detector)
- Number of distractors: 2–4

Do not run every combination. Change one variable at a time from a default setting (2 drones, average detector, 0% loss).

### 8.3 Metrics

- **Main:** success rate and **false-positive lock rate**
- Time to referent and distance flown per drone
- **MSPL**, as defined by DM3-Nav: `MSPL = SR × d* / max(d*, max_j d_j)`. `d_j` is the distance flown by drone `j`, and `d*` is the best possible longest distance for the team. With one target per mission, `d*` is simply the shortest path from the closest drone to the target, so no optimisation solver is needed.
- Bytes per second per drone (average and peak)
- Jetson: memory use, per-stage latency, VIO latency during a parse, temperature (real hardware)
- Agreement: how often drones' locks agree

### 8.4 Real hardware experiments

- Two drones, one or two adjacent rooms with an open doorway, AprilTags for drift correction.
- A safety pilot for every drone, with each drone in their sight, or a netted area. Get any approval your institution requires.
- **20–30 full trials** of the real pipeline, with varied object layouts and commands. Report success rate, false-lock rate and every failure. One demo is not enough.
- Run part of the trials at fixed height (A1), so the key comparison also exists on real drones.
- No ground computer may make decisions during a trial. A laptop may only log.
- Network measurements through walls.

---

## 9. The four verticals

Each team member joins one vertical. Two pieces of work don't fit neatly into one vertical, so they are assigned like this:

- **Swarm autonomy** (belief, auction, inspection, locking) sits in **Simulation**, because it is developed and evaluated there.
- **Evaluation and paper writing** are shared. Each vertical writes its own method and results sections. One person (suggested: Simulation lead) is **paper lead** and also owns the week-1 literature search.

Every vertical includes **Jetson Orin Nano work**, so everyone learns the board. Section 10 is the shared starting point.

### 9.1 Simulation (and swarm autonomy)

**Mission.** Build the simulated world, the simulated detector, and all the swarm decision-making. Run every simulation experiment.

**Owns.**
- Multi-room Gazebo worlds with distractor objects
- Simulated detector node (section 7)
- Scene graph, merging, predicates, belief (sections 6.3–6.4), in Python, ROS-free where possible like `explore_lib.py`
- Task auction with 3D viewpoints, heading choice, height changes, locking (sections 6.5–6.6)
- Simulated depth sensor, virtual scan, and the movement rule (section 6.8)
- **The early fixed-height versus 3D viewpoint test (week 4)**
- Query parser (section 6.1), shared with Perception if preferred
- Experiment scripts, metrics and plots; baselines B1–B4 and ablations A1–A4, in the priority order of section 8.1

**Jetson work.**
- **Hardware-in-the-loop test:** run Gazebo and SITL on the laptop and the swarm agent (scene graph + belief + auction) on a Jetson, connected through the zenoh bridge. This shows that the decision-making fits on the real board, and how much CPU it leaves for perception.
- **Parser on the Jetson:** run llama.cpp on the CPU with 2 threads; measure parse time and its effect on other processes.
- **Profiling:** use `jtop` to record the CPU and memory used by each node. Decide whether anything needs porting to C++.

**What to learn, in order.**
1. ROS 2 basics (2.1), our codebase (2.3), Gazebo (2.21)
2. Occupancy grids and frontiers (2.4), auctions (2.5)
3. Belief, entropy, information gain (2.13), referring expressions and predicates (2.12)
4. Scene graphs (2.11), 3D boxes and IoU (2.10)
5. Next-best-view (2.14)
6. Small LLMs and constrained decoding (2.16)
7. Evaluation metrics (2.22)

**First tasks (week 1–2).**
- Run the existing two-drone exploration in simulation and read `explore.md`.
- Build one multi-room world with 3 bags and 2 desks, with bags on, under and beside the desks.
- Write the simulated detector with a 3D line-of-sight check, and check its output in RViz.

**Depends on.** Perception for the real error numbers used to calibrate the simulated detector (week 5). Network for the `netem` loss profiles.

### 9.2 Real-life perception and point cloud grounding

**Mission.** Make the drone see: VIO for position, and the pipeline from camera image to 3D objects with attributes.

**Owns.**
- D435i set-up on the Jetson (driver, aligned depth, calibration)
- VIO (Isaac ROS Visual SLAM) feeding ArduPilot EKF3; AprilTag drift correction and the shared world frame
- Detector, attribute scoring and MobileCLIP as TensorRT engines
- Local 3D map from depth on the real drone, with the projector alternating between depth and VIO frames (section 6.8)
- 3D grounding: depth in box → points → cluster → box (section 6.2)
- The `Detections` publisher (same message as the simulated detector)
- Measuring real detection errors (box position error, missed detections, false positives) to calibrate the simulated detector
- Benchmarks: rate, latency and memory of each stage on the Jetson

**Jetson work.** Almost all of it: JetPack, Docker images, TensorRT engine building, Isaac ROS, performance tuning. This vertical becomes the team's Jetson expert and should help the others in week 1.

**What to learn, in order.**
1. Jetson and JetPack (2.20), ROS 2 basics (2.1)
2. RGB-D cameras and point clouds (2.7), coordinate frames (`tf2`, in 2.6)
3. VIO and flying without GPS (2.6), ArduPilot basics (2.2)
4. Open-vocabulary detection (2.8), TensorRT and ONNX (2.15)
5. CLIP embeddings (2.9), 3D boxes (2.10)

**First tasks (week 1–2).**
- Flash a Jetson, install `jtop`, get the D435i publishing colour, depth and IMU in ROS 2.
- Run Isaac ROS Visual SLAM with the D435i on the bench (handheld) and record drift over a walk around the room.
- Export YOLO-World to TensorRT and measure its frame rate.

**Depends on.** Mech design for the camera mount and vibration damping (needed before VIO flight tests). Simulation for the message definitions.

**Key milestone.** A real drone hovering on VIO with no GPS by **week 3 (24 January)**. The test must include turning slowly on the spot, facing a plain wall, and the stop-and-land response when tracking is lost. This is the largest risk in the project; ask for help early if it slips.

### 9.3 Network meshing

**Mission.** Make the drones talk reliably to each other through walls without an access point, and measure what the network can and cannot do.

**Owns.**
- batman-adv on the Jetsons (kernel module, mesh Wi-Fi configuration), plus a fallback plan
- zenoh bridge on the Jetsons over the mesh
- `tc netem` loss and bandwidth profiles for simulation experiments
- Network measurements: throughput, latency and loss across 0, 1 and 2 walls and with 1 relay hop
- Bandwidth accounting for every `/swarm/*` topic
- The transient-local late-join test for `MissionGraph`
- Antenna placement (with Mech design)

**Jetson work.**
- **Kernel module:** check whether the Jetson's Linux kernel (L4T) includes batman-adv. If not, build and load it. This is a valuable learning exercise in how the Jetson's Linux works.
- **Wi-Fi hardware:** check whether the Jetson's Wi-Fi card supports ad-hoc or mesh mode. If not, choose a USB or M.2 adapter that does.
- **Measurements on the board:** `iperf3` between two Jetsons, `ros2 topic bw` for each topic, and the CPU cost of the bridge (`jtop`).

**What to learn, in order.**
1. Networking basics: IP addresses, subnets, interfaces, routing (any introductory networking course or tutorial)
2. Mesh networking and batman-adv (2.19)
3. Zenoh and the bridge (2.18), ROS 2 QoS (2.1)
4. Jetson and JetPack (2.20), including how its kernel is built
5. `tc netem`, `iperf3`

**First tasks (week 1–2).**
- Get two Jetsons talking through the existing zenoh bridge over the hotspot, as in the repository docs.
- Check batman-adv and Wi-Fi mode support on the Jetson; report by end of week 2.
- Write three `netem` profiles (good, medium, bad) the Simulation vertical can apply.

**Fallback.** If batman-adv is not working by week 5, experiments use ordinary Wi-Fi plus `netem`, and the paper states this. Mesh stays a goal for a later version.

**Depends on.** Mech design for antenna placement. Perception and Simulation for the real message rates.

### 9.4 Mech design

**Mission.** Build drones that carry the Jetson, D435i, rangefinder and Wi-Fi safely, fly stably indoors and keep the electronics cool and powered.

**Owns.**
- Frame choice or modification; CAD and 3D-printed mounts for the Jetson (with cooling), D435i (forward-facing; choose the downward tilt with Simulation and Perception, because it decides what is visible at each height), downward rangefinder (clear view of the floor), antennas
- Power: a dedicated regulator for the Jetson sized for peak draw, wiring, connectors
- Vibration damping for the camera and the flight controller
- Weight, centre of gravity, thrust-to-weight check, flight time estimate
- Prop guards and indoor flight safety equipment
- Build and maintenance of all drones; a spare parts list

**Jetson work.**
- **Power measurement:** measure the Jetson's power draw in each power mode, idle and under full load (VIO + detector + parser), using `jtop` or `tegrastats`. These numbers size the regulator and the battery.
- **Thermal test:** run the full load for 15 minutes in the planned enclosure, with and without simulated airflow. Record temperatures and whether the board throttles. Design cooling from this.
- **Brown-out test:** check the Jetson keeps running when the battery voltage dips during hard manoeuvres (bench supply test).
- **Vibration test:** with the drone tethered or props removed and motors running, record the D435i IMU on the Jetson, and compare the noise with and without damping. Share the data with Perception, because it directly affects VIO.

**What to learn, in order.**
1. Drone mechanical design basics (2.23)
2. ArduPilot basics and vibration logging (2.2, 2.23)
3. Jetson and JetPack, especially power modes and `jtop` (2.20)
4. RGB-D camera field of view and mounting (2.7)
5. CAD and 3D printing (whichever tool the team already uses)

**First tasks (week 1–2).**
- Weigh all components and estimate total weight, thrust-to-weight and flight time.
- Measure Jetson power and temperature on the bench under load.
- Draft mounts for the Jetson and D435i.

**Depends on.** Perception for the camera position and tilt; Network for antenna placement.

---

## 10. Jetson Orin Nano onboarding (everyone)

Everyone should complete this in week 1, regardless of vertical. The Perception vertical leads it.

**Step by step.**
1. **Flash JetPack 6** (Ubuntu 22.04 based) by following NVIDIA's getting-started guide. Write down the exact JetPack version; everyone should use the same one.
2. **Set up remote access:** SSH from your laptop, and connect to Wi-Fi.
3. **Install `jtop`:** `sudo pip3 install -U jetson-stats`, reboot, run `jtop`. Learn the pages: CPU, GPU, memory, temperature, power.
4. **Learn power modes:** `sudo nvpmodel -q` shows the current mode, `sudo nvpmodel -m <n>` changes it. Run `sudo jetson_clocks` for maximum clocks during benchmarks, and note which mode each measurement used.
5. **Install ROS 2 Humble** and our repository dependencies, as for the Raspberry Pi in `docs/setup_and_launch.md`. Then run `swarm/scripts/check_ready.sh`.
6. **Try one GPU program:** run a sample from Jetson AI Lab or a jetson-containers image, and watch the GPU and memory in `jtop` while it runs.
7. **Measure an idle baseline:** memory used, power and temperature at rest. Everyone's later measurements start from this.

**Shared rules for the boards.**
- Keep a **board log** (a shared file or sheet): who uses which board, which JetPack version, which changes were made.
- There will be only 2–3 boards. Agree on a booking schedule, with priority for Perception until VIO works.
- Before any flight, the board must be back to the agreed set-up (same JetPack, same packages, `check_ready.sh` passes).

---

## 11. Timeline and decision points

**Week 1 starts on Monday 4 January 2027**, when hardware work can begin. All week numbers in this document count from there. Work that needs no hardware starts now.

| When | Simulation | Perception | Network | Mech design |
|---|---|---|---|---|
| **Now to 3 Jan** | Literature search; multi-room world; simulated detector | Background reading; detector tests on a laptop | `netem` profiles on a laptop | Weight estimate and mount designs from datasheets |
| **Weeks 1–2** (4–17 Jan) | Interfaces agreed; simulated depth sensor; heading choice | Jetson onboarding for all; D435i in ROS 2; VIO on the bench; detector in TensorRT | Two Jetsons over zenoh; batman-adv feasibility report | Power, thermal and vibration tests; first drone rebuilt |
| **Week 3** (18–24 Jan) | Scene graph and belief working in sim | **VIO hover on one drone** | Mesh between two Jetsons, or fallback chosen | Support hover tests |
| **Week 4** (25–31 Jan) | **Early A1 test: fixed height vs 3D viewpoints** (one drone, no auction needed) | 3D grounding; `Detections` published | Bandwidth per topic measured | Fixes from hover tests |
| **Weeks 5–8** (Feb) | Auction with 3D viewpoints; locking; full loop in sim; hardware-in-the-loop on Jetson | Full pipeline benchmark; local 3D map onboard; error numbers for sim calibration | Through-wall, late-join and loss tests | Second drone ready; thermal and power fixes |
| **Weeks 9–12** (1–28 Mar) | Ablations A1–A4; baseline B1, then B2–B4; sweeps | Pipeline running on both drones | Support hardware tests | Flight tests of both drones, including height changes |
| **Week 12** (22–28 Mar) | **Two real drones resolving one ambiguous query** (everyone) | | | |
| **Weeks 13–16** (29 Mar – 25 Apr) | **20–30 real trials** (everyone); writing starts | | | |
| **Weeks 17–21** (26 Apr – 30 May) | Finish writing; internal review; buffer; **RA-L submission** | | | |

**Decision points.**

| When | Question | If no |
|---|---|---|
| End of week 1 | Is the research gap still open after the literature search? | Change the angle now |
| Week 3 | Does a real drone hover, turn and land safely on VIO? | Move people onto VIO. Everything on real drones waits for this. |
| Week 4 | Do 3D viewpoints clearly reduce false locks compared with a fixed height? | The drone argument is weak. Rethink the paper's angle before building more. |
| Week 12 | Is the full system clearly better than the baselines in simulation, and can two real drones complete the task repeatedly? | Use the buffer, and aim for ICRA 2028 if it is not enough |
| Week 16 | Are there enough real trials for solid results? | Keep flying and submit later, or to ICRA 2028. A simulation-only paper is too close to GoalSwarm and CoRelNav. |

RA-L has no fixed deadline, so quality decides when we submit. Do not drift, though: the CoRelNav/CoSeek group is moving quickly (section 3.5).

---

## 12. Risks

| Risk | Likelihood | Impact | Mitigation |
|---|---|---|---|
| VIO unstable indoors or drifts too much | High | Very high | Start in week 1; AprilTags; vibration damping; bench testing before flight |
| Drones disagree on the world frame, so the same object appears twice | High | High | Measured start positions; shared AprilTags; merge thresholds tolerant to some drift |
| Jetson overloaded (VIO slowed by perception) | Medium | High | Benchmarks in week 5; lower detector rate; CPU-only parser |
| batman-adv not available or Wi-Fi card unsuitable | Medium | Medium | Check in week 1–2; fallback to Wi-Fi + `netem` |
| Detector weak on our real objects | Medium | Medium | Choose distinct test objects; tune the vocabulary; calibrate the simulated detector honestly |
| A close paper already exists | Medium | High | Week-1 literature search |
| The CoRelNav/CoSeek group publishes a combined or drone version first | Medium | High | Weekly arXiv check; early arXiv posting if allowed; real flights are the hardest part to match |
| Camera or VIO failure removes position and obstacle sensing together | Medium | Very high | Stop-and-land response tested before free flight; textured test rooms at first; slow turns |
| Drone hits something it cannot see beside or behind it | Medium | High | Movement rule in section 6.8; prop guards; larger teammate separation; small side and rear distance sensors if tests show a need |
| Depth holes on plain walls treated as free space | Medium | High | Holes are always unknown; projector on for depth frames; wall tests before flight |
| Rangefinder jumps over furniture and the drone climbs | Medium | Medium | Planner avoids furniture; ArduPilot set-up tested with a slow pass over a desk |
| 3D viewpoints give no clear benefit | Medium | Very high | Test by week 4, before building the full auction |
| Changing height causes collisions or downwash problems | Medium | High | Horizontal separation at all heights; local 3D map check; height limits; test in simulation, then with one drone |
| Indoor flight safety (drones out of the pilot's sight) | Medium | High | Adjacent rooms with a doorway; one pilot per drone; netted area; approvals |
| Jetson overheats or browns out in flight | Medium | High | Mech design's thermal and power tests before flight |
| Not enough boards for everyone to learn | Medium | Low | Booking schedule; hardware-in-the-loop tests need only one board |

---

## 13. Open decisions

To settle in the first team meeting.

1. RA-L submission rules: page limit, and whether an accepted paper can be presented at ICRA 2028.
2. Who leads each vertical; who is paper lead.
3. Detector: YOLO-World or NanoOWL (decide after the week-2 benchmark).
4. Whether to use NanoSAM masks or depth clustering (decide after the benchmark).
5. Carrier board for the Jetson, and the frame.
6. Supported vocabulary for the first experiments: target classes, anchor classes, attributes.
7. Exact predicate definitions and thresholds (Simulation writes a proposal by week 3).
8. Whether to add an evaluation in Habitat/HM3D, which CoRelNav, DM3-Nav and GoalSwarm use. It makes comparison easier but adds work; Gazebo with SITL gives more realistic flight.
9. The test rooms for hardware experiments and the safety set-up.
10. Camera tilt and the allowed height range.

11. Local 3D map software, on CPU or GPU (decide after the week-5 benchmark).
12. Safe turn rate, and how long "recently seen" space stays trusted.

*Settled:* MSPL follows the DM3-Nav definition (section 8.3). Sensors are the D435i and a downward rangefinder, with no LiDAR. The target is RA-L in May 2027.

---

## 14. Reading list

**Read first (everyone)**
- This repository's `README.md`, `mission/decentralised/README.md` and `mission/decentralised/explore.md`
- ROS 2 Humble beginner tutorials: https://docs.ros.org/en/humble/Tutorials.html
- Jetson Orin Nano getting started: https://developer.nvidia.com/embedded/learn/get-started-jetson-orin-nano-devkit

**Closest papers (everyone should read CoRelNav; paper lead reads all)**
- CoRelNav: relational multi-robot navigation. https://arxiv.org/abs/2609.27720
- CoSeek: decentralised search under limited communication. https://arxiv.org/abs/2612.18679
- DM3-Nav: decentralised multi-agent semantic navigation, defines MSPL. https://arxiv.org/abs/2604.22014
- GoalSwarm: multi-UAV open-vocabulary object navigation. https://arxiv.org/abs/2603.12908
- HEROIC: air-ground collaborative search. https://arxiv.org/abs/2609.19803
- MR-COGraphs: communication-efficient multi-robot scene graphs. https://arxiv.org/abs/2412.18381
- Strader et al.: language-grounded planning with multi-robot scene graphs. https://arxiv.org/abs/2506.07454
- ScoutVLA: active perception with one drone. https://arxiv.org/abs/2606.14772
- SceneGraphGrounder: relational grounding by graph matching. https://arxiv.org/abs/2605.21788
- DGSG-Mind: relational grounding with dynamic scene graphs. https://arxiv.org/abs/2605.29879
- Onboard drone VLAs, for the speed comparison: AeroVLA+ https://arxiv.org/abs/2612.03001, AeroWAM https://arxiv.org/abs/2612.12981, OpenFlyV2 https://arxiv.org/abs/2610.39287

**Core papers for the method (Simulation and paper lead)**
- Hydra: real-time 3D scene graphs. https://arxiv.org/abs/2201.13360
- ConceptGraphs: open-vocabulary 3D scene graphs. https://concept-graphs.github.io/
- Clio: task-driven open-set 3D scene graphs. https://arxiv.org/abs/2404.13696
- HOV-SG: hierarchical open-vocabulary 3D scene graphs. https://arxiv.org/abs/2403.17846
- Kimera-Multi: distributed multi-robot metric-semantic SLAM. https://arxiv.org/abs/2106.14386
- Hydra-Multi: collaborative 3D scene graph construction. https://arxiv.org/abs/2304.13487
- ScanRefer: 3D referring expressions. https://arxiv.org/abs/1912.08830
- Dias et al., market-based multi-robot coordination survey, Proc. IEEE 2006
- Bircher et al., receding-horizon next-best-view planning, ICRA 2016
- Anderson et al., evaluation of embodied navigation agents (SPL). https://arxiv.org/abs/1807.06757

**Perception**
- YOLO-World. https://arxiv.org/abs/2401.17270
- CLIP. https://arxiv.org/abs/2103.00020
- MobileCLIP. https://github.com/apple/ml-mobileclip
- NanoOWL and NanoSAM. https://github.com/NVIDIA-AI-IOT/nanoowl, https://github.com/NVIDIA-AI-IOT/nanosam
- Isaac ROS Visual SLAM. https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/index.html
- RealSense projection guide. https://github.com/IntelRealSense/librealsense/wiki/Projection-in-RealSense-SDK-2.0
- Scaramuzza & Fraundorfer, Visual Odometry tutorial, IEEE RAM 2011

**Networking**
- batman-adv wiki. https://www.open-mesh.org/projects/batman-adv/wiki
- Zenoh. https://zenoh.io/docs/
- zenoh ROS 2 bridge. https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds
- netem. https://man7.org/linux/man-pages/man8/tc-netem.8.html

**Mechanical**
- ArduPilot vibration damping and measurement. https://ardupilot.org/copter/docs/common-vibration-damping.html
- eCalc. https://www.ecalc.ch/

**Textbooks (reference, not cover to cover)**
- Thrun, Burgard, Fox, *Probabilistic Robotics*, MIT Press 2005: chapters 2 and 9
- MacKay, *Information Theory, Inference, and Learning Algorithms* (free online): chapters 2 and 8
