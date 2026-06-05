# Tracking V3 Dist Cleanup Conclusions - 2026-06-05

## Cleanup Scope

The large generated experiment artifacts under `D:\code\slam-refactor\dist`
were cleared after preserving the current conclusions here. Build/runtime output
directories `dist\build`, `dist\bin`, `dist\include`, and `dist\lib` are kept.

## Current Kept Algorithm Conclusion

The retained Tracking V3 validator direction is the rotation-only particle
recovery gate:

- Low correspondence plus large translation is rejected, including particle
  fallback recovery. This avoids the `bareEquip02_lower 201..500` wrong branch
  around source index `333`.
- Low correspondence plus large rotation can be accepted only when it is a
  particle fallback recovery and the basic geometry checks already pass. This
  keeps the useful recovery behavior for `bareEquip03_upper 201..500` without
  allowing the large-translation failure mode.
- The tested "projective candidate evidence" exception for large-translation
  particle recovery is rejected. It recovered the `03_upper` tail but caused
  `02_lower` to diverge badly, reaching about `40 mm / 26 deg` direct RT error.

## Best Verified Run Before Cleanup

Output root before cleanup:

```text
D:\code\slam-refactor\dist\tracking-v3-rotation-only-particle-gate-check
```

`bareEquip03_upper 201..500`:

- V3 valid poses: `268/300`
- Common V3/legacy poses: `245`
- Direct RT: mean `0.967 mm / 0.609 deg`, p95 `1.817 mm / 1.247 deg`,
  max `3.721 mm / 3.191 deg`
- Adjacent relative RT: p95 `1.292 mm / 0.926 deg`,
  max `3.902 mm / 2.540 deg`

`bareEquip02_lower 201..500`:

- V3 valid poses: `278/300`
- Common V3/legacy poses: `252`
- Direct RT: mean `3.577 mm / 2.271 deg`, p95 `4.751 mm / 2.881 deg`,
  max `6.099 mm / 4.055 deg`
- Adjacent relative RT: p95 `0.693 mm / 0.719 deg`,
  max `3.008 mm / 1.846 deg`

## Verification Before Cleanup

- `cmake --build D:\code\slam-refactor\dist\build\x64 --config Release --target TrackingV3ContractTest`
- `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
- `cmake --build D:\code\slam-refactor\dist\build\x64 --config Release --target SlamSample`
- `git diff --check` passed with only the known CRLF warning for
  `src/Interface/SlamInterface.cpp`.
