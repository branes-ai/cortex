# Mission profile requirements


### 1. High-Speed Drone Swarm (200 MPH / 90 m/s)

| Algorithmic Step / Data Stream | Target Freq. | Raw Compute Demand | Arithmetic Precision | Raw Operand Bandwidth | Primary Hardware Bottleneck |
| --- | --- | --- | --- | --- | --- |
| **Sensor Ingestion Stream** | 500 Hz | *8.29 GB/s ingress* | *N/A (I/O)* | **8.29 GB/s** | Dedicated ISP / PHY line capture |
| **1.1 Dense Optical Flow** | 500 Hz | 4.14 TOPS | INT8 / FP16 | **6.21 TB/s** | Matrix Vector Unit RF-to-ALU bus |
| **1.2 Factor Graph Opt.** | 500 Hz | 4.60 GFLOPS | FP32 | **27.60 GB/s** | Vector SIMD register file width |
| **1.3 Non-Linear MPC** | 500 Hz | 1.33 TFLOPS | FP32 | **7.98 TB/s** | High TFLOPS dense FP32 execution blocks |
| **1.4 Tightly-Coupled VIO** | 100 Hz | 15 GFLOPS | FP32 | **90 GB/s** | Sparse linear algebra memory stalls |
| **1.5 Map-Based VPS** | 5 Hz | 40 TOPS | INT8 / FP16 | **60 TB/s** (internal) | Tensor pipeline RF-to-ALU bus; map streaming from LPDDR is separate, < 25 GB/s |

---

### 2. ISR Quadruped (Unstructured Terrain & Indoor Mapping)

| Algorithmic Step / Data Stream | Target Freq. | Raw Compute Demand | Arithmetic Precision | Raw Operand Bandwidth | Primary Hardware Bottleneck |
| --- | --- | --- | --- | --- | --- |
| **Sensor Ingestion Stream** | 30 Hz | *1.14 GB/s ingress* | *N/A (I/O)* | **1.14 GB/s** | Multi-channel MIPI deserialization |
| **2.1 VLA Spatial Reasoning** | 30 Hz | 735 TOPS | FP4 / FP8 | **735.00 TB/s** | Tensor Core weight-streaming bus |
| **2.2 Dense TSDF Mapping** | 30 Hz | 30 GFLOPS | FP32 | **180 GB/s** | Pseudo-random 3D memory crossbar |
| **2.3 Whole-Body Control** | 1000 Hz | 0.45 GFLOPS | FP32 | **2.70 GB/s** | Core-to-core I/O latency limits |
| **2.4 Iterated LIO** | 50 Hz | 8 GFLOPS | FP32 | **48 GB/s** | Point-cloud tree-traversal logic |
| **2.5 SLAM Pose Graph** | 1 Hz | 20 GFLOPS | FP32 | **120 GB/s** | Bursty sparse matrix solver lanes |

*Note: For step 2.1, an average coefficient of 1.0 Byte/OP is utilized to represent the mixed FP4/FP8 transformer execution footprint.*

---

### 3. Heavy Logistics UGV (Human-Centric Safe Operations)

| Algorithmic Step / Data Stream | Target Freq. | Raw Compute Demand | Arithmetic Precision | Raw Operand Bandwidth | Primary Hardware Bottleneck |
| --- | --- | --- | --- | --- | --- |
| **Sensor Ingestion Stream** | 30-60 Hz | *6.30 GB/s ingress* | *N/A (I/O)* | **6.30 GB/s** | PCIe Gen4 / 25GbE infrastructure |
| **3.1 Cross-Attention Fusion** | 30 Hz | 5,400 TOPS | INT8 / FP8 | **8,100 TB/s** | NPU cluster interconnect network |
| **3.2 Behavior Prediction** | 20 Hz | 240 GFLOPS | FP16 / BF16 | **720 GB/s** | Autoregressive decoding lanes |
| **3.3 Parallel MPPI Planner** | 20 Hz | 2 GFLOPS | FP32 | **12 GB/s** | Massively parallel SIMD execution |
| **3.4 Multi-Modal Odometry** | 60 Hz | 25 GFLOPS | FP32 | **150 GB/s** | EKF state propagation pipelines |
| **3.5 Urban HD Map VPS** | 10 Hz | 120 TOPS | INT8 / FP8 | **180 TB/s** | Spatial cross-attention crossbars |
