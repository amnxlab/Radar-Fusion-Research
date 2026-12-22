# Radar Fusion Research

Multi-band FMCW radar fusion for UAV detection: two MATLAB radar models (5.8 GHz and 24 GHz) and a planned fusion, calibration and evaluation chain.

> **Status: early research, Phase 0 of 6 complete.** The two single-band radar models are implemented. The fusion, calibration and evaluation modules are planned: their folders hold design notes only, and the `.m` files they describe do not exist yet.

## What is in the repository

| Path | State | Contents |
|---|---|---|
| `R1_model.m`, `R2_model.m` | Implemented | Single-band FMCW radar models (Tx/Rx, dechirping, detection and plotting) |
| `docs/model_fixes_feb2026.md` | Written | Phase 0 corrections to the models, including the input-referred noise fix |
| `docs/tasks-to-finish.md` | Written | Roadmap for Phases 1 to 6 |
| `fusion/` | Planned | Design notes for alignment, adaptive fusion selection, fuzzy weighting and Kalman tracking |
| `calibration/` | Planned | Design notes for a common reference plane between the two bands |
| `evaluation/` | Planned | Planned metrics and targets for the fused system |

## Roadmap

The phases, tasks and dependencies are in [docs/tasks-to-finish.md](docs/tasks-to-finish.md). Next is Phase 1: replacing constant RCS with a fluctuating (Swerling II) target model.

## Related

- [FMCW-Radar-MATLAB-Pipeline](https://github.com/amnxlab/FMCW-Radar-MATLAB-Pipeline): the single-chain FMCW processing pipeline.

Author: Ahmed Amin · [linkedin.com/in/amnxlab](https://www.linkedin.com/in/amnxlab/)
