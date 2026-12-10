# A Simulation-Based Framework for Dataset Generation in Heterogeneous IoT Networks

Official **NS-3** simulation framework and dataset generation scripts accompanying the paper:
> **"A Simulation-Based Framework for Dataset Generation in Heterogeneous IoT Networks"**  
> *Amel Hadj Mohand, Sabrina Mokrani, and Mehammed Daoui*

---

## Overview

This repository provides a unified NS-3.43 simulation framework for generating datasets in heterogeneous IoT networks where **LoRaWAN**, **Sigfox**, and **Wi-Fi 6** coexist across **six heterogeneous IoT application profiles**.

Node activation is governed by a conditioned compound **Non-Homogeneous Poisson Process (NHPP)** wave-based scheduler spanning Warm-up, Peak Activity, and Cool-down regimes. For each node, the framework records context(application, technologie, network load, distance to AP, mobility speed), QoS (PDR, delay, jitter), and energy attributes (initial state of charge, consumed energy, and energy per packet).

## Reproducibility

To support reproducible research, the complete ns-3 simulation framework, the generated dataset, and a data dictionary specifying each feature's type, unit, and valid range are publicly available in this repository (see [Data Dictionary](#data-dictionary)).

---

## Repository Structure

```text
├── scratch/
│   ├── iot-dataset.cc        # Main NS-3 C++ simulation script
│   └── iot-dataset.h         # Simulation definitions and helper declarations
├── test1003007200.csv        # Sample output dataset
├── LICENSE                   # GNU General Public License v2.0 (GPL-2.0)
└── README.md

```
---

## Prerequisites

- **ns-3 base framework**: ns-3.43.
- **External ns-3 modules**:

| Module | Repository | Reference |
|--------|------------|-----------|
| LoRaWAN | [signetlabdei/lorawan](https://github.com/signetlabdei/lorawan) | D. Magrin, M. Capuzzo, and A. Zanella, "A thorough study of LoRaWAN performance under different parameter settings," *IEEE Internet of Things Journal*, vol. 7, no. 1, pp. 116–127, 2020, [doi:10.1109/JIOT.2019.2946487](https://doi.org/10.1109/JIOT.2019.2946487) |
| Sigfox | [DEIS-Tools/ns3-sigfox](https://github.com/DEIS-Tools/ns3-sigfox) | M. Naeem, M. Albano, D. Magrin, B. Nielsen, and K. Guldstrand, "A Sigfox module for the network simulator 3," in *Proc. Workshop on ns-3 (WNS3)*, 2022, pp. 81–88, [doi:10.1145/3532577.3532599](https://doi.org/10.1145/3532577.3532599) |

---

## Installation & Build

1. Place the `lorawan` and `sigfox` modules inside `ns-3.43/src/`.

2. Copy the main simulation file into the `scratch/` directory:

3. Configure and build ns-3:

   ```bash
   cd ns-3.43
   ./ns3 configure --enable-examples --enable-tests
   ./ns3 build
   ```

---

## Running Simulations

### Command-Line Parameters

| Parameter | Type | Description |
|-----------|------|-------------|
| `--nbreNode` | `uint32_t` | Total number of nodes *N* (1 centralized server + *N*−1 IoT devices) |
| `--simTime` | `double` | Total simulation horizon *T* in seconds |
| `--areaX` | `double` | Deployment area width *X*<sub>max</sub> in meters |
| `--areaY` | `double` | Deployment area height *Y*<sub>max</sub> in meters |
| `--seed` | `uint32_t` | RNG run number (`RngSeedManager::SetRun`) for reproducibility |
| `--outFile` | `string` | Path to the output CSV dataset file |

### Example

The following command generates a dataset with *N* = 100 nodes over a 300 × 300 m² area for 7200 s:

```bash
./ns3 run "scratch/iot-dataset --nbreNode=100 --simTime=7200 --areaX=300 --areaY=300 --seed=1 --outFile=test503007200.csv"
```

## Output Dataset

Each run produces a CSV file with one row per node, containing context, mobility, QoS (PDR, delay, jitter), and energy attributes. See `sample_data/test1003007200.csv` for an example.

---

## Data Dictionary

Each row of the output CSV describes one IoT node during one simulation run. *N* is the total number of nodes and *T* the simulation horizon (s).

| Feature | Type | Unit | Valid range | Description |
|---------|------|------|-------------|-------------|
| `NodeId` | Integer | – | [0, *N*−1]  | ns-3 node identifier |
| `ActivationTime` | Float | s | [0, *T*] | Simulation time at which the node becomes active |
| `StoppedTime` | Float | s | [`ActivationTime`, *T*] | Simulation time at which the application terminates |
| `Technology` | Categorical | – | {`WiFi`, `LoRa`, `SigFox`} | Assigned radio access technology (RAT) |
| `NetworkLoad` | Integer | nodes | [1, *N*−1]  | Number of concurrently active nodes on the same RAT at activation time |
| `Application` | Categorical | – | {`HVAC`, `LIGHT`, `EMERGENCY`, `SURVEILLANCE`, `VR/AR`, `VOIP`} | IoT traffic profile (six profiles) |
| `MobilitySpeed` | Float | m/s | [0, `20`] | Node speed across the deployment area (0 = static) |
| `DistanceToAP` | Float | m | [0, √(*X*<sub>max</sub>² + *Y*<sub>max</sub>²)] | Euclidean distance to the serving Wi-Fi access point or LPWAN gateway |
| `PDR` | Float | % | [0, 100] | Packet Delivery Ratio: received / transmitted packets |
| `AvgDelay` | Float | ms | ≥ 0 | Mean end-to-end packet delay |
| `Jitter` | Float | ms | ≥ 0 | Mean inter-packet delay variation |
| `InitialSoC` | Float | % | (0, 100]  | Initial battery state of charge |
| `ConsumedEnergy` | Float | J | ≥ 0 | Total energy consumed during the active period |
| `EnergyPerPacket` | Float | J/packet | ≥ 0 | Mean energy cost per transmitted packet |


---

## License

This project is licensed under the **GNU General Public License v2.0 (GPL-2.0)**. See the [LICENSE](LICENSE) file for details.

---

## Citation

If you use this simulation framework or dataset in your research, please cite our paper:

```bibtex
@article{Hadjmohand2026HeterogeneousIoT,
  author  = {Hadj Mohand, A. and Mokrani, S. and Daoui, M.},
  title   = {A Simulation-Based Framework for Dataset Generation in Heterogeneous {IoT} Networks},
  journal = {TODO},
  year    = {2026},
  doi     = {TODO}
}
```
