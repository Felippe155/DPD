# DPD/Filter (filter)

## What it does
Applies the digital predistortion (DPD) itself: a real-coefficient Memory
Polynomial predistorter that pre-warps `input_axis` before it reaches the PA,
so that the PA + predistorter combination behaves linearly. Coefficients are
computed offline (see `memory_polynomial.m`) and loaded into `weights[4]` via
`configctl`.

## How it works
### Model
Non-linearity orders K=2 (odd orders 1 and 3 only) and memory depth M=2:

```
y[n] = w0*x[n]   + w1*x[n-1]
     + w2*x[n]^3 + w3*x[n-1]^3
```

`weights[tap]` maps to `(order, delay)` the same way `configctl_defs` and
`memory_polynomial.m`'s `coeffs_real(idx)`, `idx=(k-1)*M+m`, do:

| tap | order | delay |
| :-: | :---: | :---: |
|  0  |   1   |   0   |
|  1  |   1   |   1   |
|  2  |   3   |   0   |
|  3  |   3   |   1   |

The general memory-polynomial basis function is `x[n-m]*|x[n-m]|^(order-1)`.
`tdata` carries a real-valued (not complex I/Q) fixed-point sample, and for
every order used here `order-1` is even, so `|x|^(order-1) = x^(order-1)`:
the basis functions reduce to plain odd integer powers of `x[n-m]` and no
magnitude/CORDIC hardware is needed.

### Fixed point
* `tdata`: signed Q1.(DATA_WIDTH-1), full scale +-1.
* `weights[i]`: signed Q1.11, 12 bits, matching `quantize_fixed_point.m`
  (`WL=12, FL=11`).

Every multiply is rescaled back to its operand's Q-format by an arithmetic
right shift, then saturated (not wrapped) to guard against coefficient/signal
combinations that would otherwise overflow.

### Bypass
When `bypass` is asserted the sample is forwarded unmodified, matching the
"no predistortion" (`y_no_dpd`) path used offline to characterize the PA
before fitting new coefficients.

### Pipeline / flow control
4 registered stages: capture+delay line -> square -> cube+weight multiply ->
accumulate+output. Weights and `bypass` are latched together with each
sample at stage 0 so an AXI-Lite coefficient update never corrupts a sample
already in flight.

There's no elastic (skid) buffering: whenever the output stage holds a valid
result that `output_axis.tready` hasn't accepted yet, `enable` drops and the
entire pipeline (including `input_axis.tready`) freezes for that cycle, so no
in-flight sample is ever dropped or duplicated.
