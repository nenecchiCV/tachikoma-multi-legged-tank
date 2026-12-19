# Stage 1 歩行高さ限界解析

- 歩幅 reserve: 0.060 m、安全余裕: 0.010 m、走査刻み: 0.001 m
- 公称体高 0.34 m・水平姿勢・足上げ 0.04 m: 高さ場振幅上限 0.048 m、ブロック高さ上限 0.086 m
- その場旋回の理論上限: 1 足配置更新周期あたり 64.4 deg。推奨 GA ゲート: 20.0 deg

凸方向 reach は適応足配置を許す運動学的上限であり、安定した歩行系列を証明するものではない。凹方向 reach は前脚前方・後脚後方の歩幅開きを reserve する。高さ場上限は `min(positive, negative) - 0.5*footLift - safetyMargin`、ブロック上限は `positiveReach - footLift - safetyMargin` とする。GA3 候補列は、トルク制約付き静的可行領域が中心で成立し、各軸方向へ 0.03 m 以上の余裕を持ち、1 周期 10 deg 以上の旋回ができる場合だけ非ゼロとする。

完全な表: `stage1_walking_height_limits.csv`
