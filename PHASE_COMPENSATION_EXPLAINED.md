# Phase Compensation in the Lag Case, Explained Simply

This note explains why the extremum-seeking (ES) ABS controller fails when the
brake actuator is slow, why shifting the demodulation phase fixes it, and where
the number **φ = 98.9°** comes from. Section 6 has the math for the report.

---

## 1. What the ES controller is doing (the "wiggle and listen" game)

Imagine you are blindfolded on a hill and want to reach the top. You can't see
the slope, so you **wiggle your foot back and forth** and feel whether the ground
goes up or down.

* If stepping **forward** makes you go **up**, the top is ahead, so you move forward.
* If stepping forward makes you go **down**, the top is behind you, so you move back.

The ES controller does exactly this with wheel slip:

* The "hill" is the friction curve μ(λ). Its top is the best slip λ* = 0.15.
* The "foot wiggle" is the dither: the slip target is `λ_hat + a·sin(Ωt)`, a small
  sine wave at Ω = 15 rad/s.
* "Feeling the ground" is measuring friction μ and checking whether it goes up
  or down **in step with** the wiggle (multiply by `sin(Ωt − φ)` and average).

If friction rises when the wiggle pushes slip up, the controller increases `λ_hat`.
If friction falls, it decreases `λ_hat`. Over time `λ_hat` climbs to the peak.

## 2. Why a slow actuator breaks it (the "late echo" problem)

The trick only works if you compare the wiggle with the response **at the right
moment**.

The brake actuator does not react instantly. It has a time constant
τ_a = 0.08 s, so the brake torque, and therefore the slip and the friction, follow
the wiggle **late**. By the time the friction "answer" arrives, the wiggle has
already moved on.

Picture shouting in a canyon and judging the echo, but the echo comes back so late
that you confuse it with your *next* shout. You draw the wrong conclusion.

For our controller, the friction signal comes back roughly **100° late** (out of a
360° wiggle cycle). Once a signal is more than 90° late, comparing it with the
*current* wiggle gives the **opposite** answer: "uphill" looks like "downhill".
So the uncompensated controller (φ = 0) walks **down** the hill. Its slip
estimate gets pushed to the lower limit (≈ 0.03) and it only uses ~40 % of the
available friction. The car does not even slow to 1 m/s within 10 s.

## 3. The fix: listen late on purpose

If you know the echo comes back about 100° late, simply **compare it with where
your wiggle was 100° ago**, not where it is now. That is what φ does: the
controller multiplies the friction signal by `sin(Ωt − φ)` instead of `sin(Ωt)`.

* φ = 0: no correction, wrong direction, controller fails.
* φ = 98.9°: lines the "question" and the "answer" back up, and the controller climbs
  to the peak. Result: 87.5 % friction use, 4.71 s and 89.6 m to stop.

## 4. How much error is allowed? (the 90° rule)

The averaged output of the controller is proportional to

> (slope of the friction curve) × cos(phase error)

* Phase error **0°**: cos = 1, full-strength, correct direction.
* Phase error **< 90°**: cos > 0, correct direction, just slower.
* Phase error **> 90°**: cos < 0, **wrong direction**.

So φ does not have to be exact. It only has to be within **±90°** of the true lag.
Being off by 30° only costs about 13 % of the adaptation speed (cos 30° ≈ 0.87).
This is why a simple, approximate formula for φ is good enough.

## 5. Where 98.9° comes from

Between the wiggle going in and the friction signal coming out, the signal passes
through three pieces. Each one shifts its timing. We add up the shifts at the
wiggle frequency Ω = 15 rad/s:

| Piece | What it does | Phase at 15 rad/s |
|---|---|---|
| Slip controller, c/(s + c), c = 10 | Slip follows its target with a short delay | **56.3° lag** = atan(15/10) |
| Brake actuator, 1/(1 + τ_a s), τ_a = 0.08 s | Torque builds up late | **50.2° lag** = atan(15 × 0.08) |
| High-pass filter, s/(s + ω_h), ω_h = 2 | Removes the slow trend, pushes the signal slightly early | **7.6° lead** = atan(2/15) |
| **Total** | | **56.3° + 50.2° − 7.6° = 98.9°** |

Think of it like two slow pipes connected end to end, followed by one small
shortcut: the total delay is the delays added up, minus the shortcut.

### Simulation check (nominal case, τ_a = 0.08 s)

| Controller | Reaches 1 m/s | Stop time | Stop distance | Friction use | Slip-estimate error |
|---|---|---|---|---|---|
| Uncompensated (φ = 0) | no | 10 s (timed out) | 194.9 m | 40.2 % | 0.114 |
| **Compensated (φ = 98.9°)** | yes | **4.71 s** | **89.6 m** | **87.5 %** | **0.023** |

## 6. The math, for the report

Treating the inner slip loop and the actuator as two first-order lags in series,
and the friction map μ(λ) as static (no phase), the phase from dither to
high-pass-filter output at the dither frequency Ω is

$$
\varphi=\arctan\frac{\Omega}{c}+\arctan(\Omega\tau_a)-\arctan\frac{\omega_h}{\Omega}.
$$

With c = 10 s⁻¹, τ_a = 0.08 s, Ω = 15 rad/s, ω_h = 2 rad/s:
φ = 56.3° + 50.2° − 7.6° = **98.9°**.

The ES averaged gradient estimate is
$\bar\xi \approx \tfrac{a}{2}\,|G|\,\mu'(\hat\lambda)\cos(\varphi_{\text{true}}-\varphi)$,
which has the correct sign whenever $|\varphi_{\text{true}}-\varphi|<90^\circ$.

Limitations: this is a linear approximation. Strictly, the actuator sits inside
the slip controller's feedback loop, so the two do not act as fully separate lags.
The formula also ignores the friction-curve feedback into the wheel dynamics, the
ES low-pass filter, and torque limits. Because φ only needs to be within ±90°, the
approximation is adequate, and it is checked in simulation above and in Section 7.

## 7. What if the actuator lag is not exactly 0.08 s? (lag uncertainty)

In a real car the actuator speed varies (temperature, wear, fluid). The script
keeps φ = 98.9° (designed for 0.08 s) and varies the **true** lag. "Formula
phase" is what the Section 6 formula gives for the true lag:

| True lag (× assumed) | Formula phase | Phase error with φ = 98.9° | Friction use (v ≥ 5 m/s) | Stop distance |
|---|---|---|---|---|
| 0.25× (0.02 s) | 65° | 34° | 94 % | 78 m |
| 0.5× (0.04 s) | 80° | 19° | 91 % | 82 m |
| 1× (0.08 s) | 98.9° | 0° | 86 % | 90 m |
| 1.5× (0.12 s) | 110° | −11° | 81 % | 97 m |
| 2× (0.16 s) | 116° | −17° | 77 % | 105 m |
| 3× (0.24 s) | 123° | −24° | 68 % | 120 m |

What this shows:

* **The fixed 98.9° keeps working across the whole range.** The phase error stays
  well inside ±90°, so the controller always climbs in the right direction, and
  the wheel never locks at speed.
* **Performance still drops gradually for slower actuators.** This is not a phase
  problem. A slower actuator makes the inner slip loop itself sluggish and
  bouncier, so slip tracks its target less closely and the car uses less of the
  available grip.
* **Recomputing φ from the true lag did not help.** The script also tests a
  controller that knows the true lag and plugs it into the formula. It was no
  better, and was worse for lags of 1.5× and above (62–78 % friction use, with
  brief wheel lock). The linear formula is not accurate enough at large lags for
  "exact" tuning to pay off.

**Takeaway:** a single φ = 98.9° designed for the nominal actuator is robust to
large lag errors (0.25× to 3×). The loss of performance for slow actuators comes
from the inner loop, not from the phase compensation, so fixing it would require
retuning the slip controller (for example a smaller gain c), not a better φ.
