# Tracking V3 r31 Fine Attempt Analysis

Date: 2026-07-09

Source run: `dist\tracking-v3-default-retained-notify-controls-r31`

## Summary

- `bareEquip01_upper 000_300`: ratio `2.498x`, valid `216/301`, fine rows `688`, extra attempts `387`.
  - Direct max `16.817735mm`; adjacent max `4.229444mm`; first adjacent `13->14`.
  - Attempt kinds `{'0': 677, '3': 4, '10': 2, '12': 5}`; prior sources `{'2': 267, '5': 293, '1': 128}`.
- `bareEquip02_lower 000_300`: ratio `6.353x`, valid `100/301`, fine rows `1147`, extra attempts `846`.
  - Direct max `6.948399mm`; adjacent max `7.168183mm`; first adjacent `9->10`.
  - Attempt kinds `{'0': 1140, '3': 7}`; prior sources `{'2': 232, '5': 717, '1': 198}`.
- `bareEquip03_upper 000_300`: ratio `0.768x`, valid `301/301`, fine rows `344`, extra attempts `43`.
  - Direct max `7.813789mm`; adjacent max `3.185104mm`; first adjacent `69->70`.
  - Attempt kinds `{'0': 335, '12': 5, '3': 4}`; prior sources `{'2': 339, '5': 5}`.
- `bareEquip04_upper 000_300`: ratio `0.984x`, valid `289/301`, fine rows `375`, extra attempts `74`.
  - Direct max `9.664147mm`; adjacent max `1.843128mm`; first adjacent ``.
  - Attempt kinds `{'0': 356, '3': 8, '10': 6, '12': 5}`; prior sources `{'2': 318, '5': 57}`.

## Structural Conclusion

- Retained notify is no longer the bottleneck after default enablement; `motionPriorNotifySec` stays around `0.05s..0.30s` in r31.
- Attempt-explosion rows are `bareEquip01_upper` and `bareEquip02_lower`, with particle prior rows dominating (`priorSource=5`).
- The next code work should target repeated recovery/fine/coarse topology on those rows, not threshold tuning and not mesh extraction.
- User visually confirmed the r32 V3 meshes for `bareEquip01_upper`, `bareEquip02_lower`, and `bareEquip03_upper` have no issue.
- Therefore the RT offsets on these rows are not quality blockers; the remaining problem is structural runtime caused by repeated recovery/fine/coarse attempts.
