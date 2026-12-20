# Stage 1 QP ソルバベンチマーク

- ケース数: 100、ケースあたり反復: 5、シード: 1
- active-set 実装: `tachikomaActiveSetQP`
- mpcActiveSetSolver ライセンス利用可否: 0
- active-set cold median / P95: 162.2 / 831.3 µs
- active-set warm median / P95: 170.4 / 800.1 µs
- quadprog median / P95: 1891.8 / 8155.3 µs
- 等式残差最大: 2.842e-14 N または N m
- 不等式値の最大（負なら満足）: 3.634e-15
- cold/warm 解差最大: 0.000e+00 N
- active-set/quadprog 解差最大: 2.408e-09 N
- 採用 QP レート: 500 Hz（active-set P95 が 2 ms 周期内）；上位計画: 50 Hz；トルク生成/保持: 1 kHz

この MATLAB セッションでは Model Predictive Control Toolbox のライセンス checkout に失敗した。選択したフォールバック方針に従い、`tachikomaActiveSetQP` を被試験実装、`quadprog` を参照解とする。ライセンス復旧後は同じハーネスを `mpcActiveSetSolver` へ拡張できる。
