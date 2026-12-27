# FPGA 기반 EKF 항법 연산 가속기

소형 발사체의 센서 취득·항법 연산을 FPGA로 옮기고, STM32는 미션 관리·텔레메트리·로깅을 맡도록 구성한 프로젝트다. 최종 ASEC의 실제 보드 TOP에 등록된 소스와 보존된 검증 결과를 기준으로 정리했다.

센서 4종 → Sensor HUB/FIFO → 표본 선택·INIT/LOAD/RUN 제어 → C94 EKF → Packet → 20 MHz SPI → STM32 순서다. Debug UART는 계산을 막지 않는 수동 관찰 경로다. 최종본의 내부 EKF 연산 구조를 새로 바꾼 것이 아니라, 선택된 구조를 유지하면서 TOP 연결과 제어 경계의 타이밍을 맞췄다.

| 최종 통합 TOP | 사용량 | 사용률 |
| --- | ---: | ---: |
| LUT | 49,821 | 78.58% |
| FF | 64,705 | 51.03% |
| BRAM18K 환산 | 59 | 21.85% |
| DSP | 31 | 12.92% |

Vivado 2024.2 / XC7A100T / 배선 후 내부 100 MHz: **WNS +0.099 ns, WHS +0.013 ns**, setup·hold 위반 0개다. BRAM은 실제 RAMB36 28개와 RAMB18 3개이며, 환산 수치를 다시 더하지 않는다.

포스터 측정에서 IMU nominal state와 전체 21×21 covariance 예측은 28,441클럭(284.41 us), MCU CPU 사용률은 69.20%에서 27.47%로 감소했다. 이 개별 연산 시간과 전체 시스템의 최악 지연·장기 처리량은 구분한다. 지상 비교는 Pixhawk RTK 기준이며 모든 오차 지표가 개선된 것은 아니다.

[영문 소개와 포스터 미리보기](../README.md) · [원본 포스터 PDF](poster/navigation-accelerator-poster.pdf) · [검증 범위](validation.md) · [빌드 의존성](build-and-dependencies.md)

검토한 자체 RTL·수신 모듈·도구·결과를 담았다. 외부 C94 원본과 생성 IP/MCU SDK는 의존성으로 안내한다. 완전한 빌드를 위해서는 원래의 일치하는 의존 자료가 필요하다. 이번 게시에서 새 합성·구현·보드 시험은 실행하지 않았다.
