# Source scope, provenance and credits

## Included

- 65 project-owned HDL files selected from the final board project's actual registered source set.
- The final board pin/clock XDC.
- The STM32 FPGA link/PKT2 receiver module, excluding the complete SDK and unrelated mission firmware.
- Read-only host UART monitor/decoders.
- Seven extracted sensor-interface/VIO parameter references, curated results, and original technical explanations.
- The final research poster and its rendered preview, explicitly requested for the repository README.

Copied implementation files and poster assets are byte-identical to the retained final material. [publication-manifest.json](publication-manifest.json) records relative source labels, file sizes and SHA-256 values. Configuration references and written explanations are derived publication material rather than unchanged original build files.

## Kept outside this publication

The separately supplied C94 HLS/generated implementation, AMD-generated integration/vendor implementations, MCU SDK/CMSIS/RTOS dependencies, raw telemetry, build caches, bitstreams/checkpoints and historical cleanup/development logs are excluded from this reviewed source bundle. The dependency inventory records what the complete design needs. Exclusion from this publication does not mean absence from the measured final hardware implementation.

The final registered TOP snapshot is authoritative here. Older standalone IP/package snapshots and abandoned optimization candidates are not presented as the selected implementation.

## Attribution

The research poster lists **Junho Lee, Yeongjin Kim, Kyuho Lee and Minwoo Hong**, with Konkuk University affiliations. Preserve the original poster when citing or sharing the work.

The EKF arithmetic engine is the separately supplied **C94 `all_hls_nav_top`** contribution from Junho Lee. The project integration comprises sensor acquisition, buffering, navigation control, packet transport, passive debug observation and MCU reception. Final integration/timing closure preserved the engine's internal architecture.

AMD/Xilinx IP and STM32 device/software dependencies retain their respective owners' terms. This repository does not apply a blanket MIT or other license to collaborators' or vendors' material. Existing notices are preserved; contact the authors regarding reuse permissions for project-owned material where no file-level license is provided.

## Publication checks

Run `python scripts/verify_publication.py` to check recorded copied-file hashes, local Markdown links, JSON readability and Python syntax. This is a publication-integrity check, not functional FPGA verification. No source was changed or hardware flow rerun to prepare this repository.
