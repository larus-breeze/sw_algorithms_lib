# Compass calibration: plausibility check

`compass_calibrator_3D_t::calculate()` fits, per axis, a 4-parameter transfer
(offset + matrix row) from the raw induction to the field the AHRS expects in
the body frame. The expected field comes from the present attitude, so a
wrong attitude yields data that the least-squares fit matches well, but with
a solution no sensor can have.

A real magnetometer maps the field by about `gain * rotation` (soft-iron
effects and axis gains differ by some percent). So all singular values of
the 3x3 matrix are similar and its determinant is positive. The check:

    isotropy = 27 det(M)^2 / ||M||_F^6      (1 for gain * rotation)

A solution with `det(M) <= 0` (mirrored) or an isotropy below
`MAG_CALIBRATION_MIN_ISOTROPY` (0.25, about singular values 2.6 : 2.6 : 1 or
2 : 1 : 1 and worse) is rejected. The calibration in use stays, and data
collection starts again. The check does not depend on the unit (legacy
calibrations with gain ~1, microtesla calibrations with gain ~50).

The firmware logs the debug event `MAG_CALIBRATION_IMPLAUSIBLE` (value =
isotropy * 1000, negative if mirrored), followed by `MAG_CALIBRATION_DONE` or
`EXT_MAG_CALIBRATION_DONE` without the success flag.

## Data (SIL, 2026-12)

- 12 flights with the 2022 low-cost and MTi IMUs, 883 calibrations: all
  plausible solutions had an isotropy of at least 0.43 (median 0.98).
  Rejected were the three solutions that broke the attitude, e.g. a mirrored
  first solution from a new, uncalibrated low-cost magnetometer (heading
  wrong for about one hour, 43 deg with the low-cost magnetometer alone).
- 54 Larus logs (one flight per sensor from 2024 on, firmware 0.2.3 to
  0.8.3, internal and external magnetometers): 51 bit-identical to the
  version without the check, lowest accepted isotropy 0.59, 11 external
  magnetometer calibrations 0.95 to 1.0. Rejections only on three flights
  whose calibrations were useless anyway (magnetic error 13 to 42 uT); their
  heading quality did not change.

The check does not look at the offsets: a ground calibration close to iron
can give a plausible matrix with large offsets.
