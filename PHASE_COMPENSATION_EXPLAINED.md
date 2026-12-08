# Phase Compensation in the Lag Case, Explained Simply

This note explains why the extremum-seeking (ES) ABS controller fails when the
brake actuator is slow, why shifting the demodulation phase fixes it, and where
the number **φ = 110.5°** comes from. Section 6 has the math for the report.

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

For our controller, the friction signal comes back about **110° late** (out of a
360° wiggle cycle). Once a signal is more than 90° late, comparing it with the
*current* wiggle gives the **opposite** answer: "uphill" looks like "downhill".
So the uncompensated controller (φ = 0) walks **down** the hill. Its slip
estimate gets pushed to the lower limit (≈ 0.03) and it only uses ~40 % of the
available friction. The car does not even slow to 1 m/s within 10 s.

## 3. The fix: listen late on purpose

If you know the echo comes back 110° late, simply **compare it with where your
wiggle was 110° ago**, not where it is now. That is what φ does: the controller
multiplies the friction signal by `sin(Ωt − φ)` instead of `sin(Ωt)`.

* φ = 0: no correction, wrong direction, controller fails.
* φ = 110.5°: lines the "question" and the "answer" back up, and the controller climbs
  to the peak. Result: 89 % friction use, 86.8 m stopping distance.

## 4. How much error is allowed? (the 90° rule)

The averaged output of the controller is proportional to

> (slope of the friction curve) × cos(phase error)

* Phase error **0°**: cos = 1, full-strength, correct direction.
* Phase error **< 90°**: cos > 0, correct direction, just slower.
* Phase error **> 90°**: cos < 0, **wrong direction**.

So φ does not have to be exact. It only has to be within **±90°** of the true lag.
Being off by 30° only costs about 13 % of the adaptation speed (cos 30° ≈ 0.87).

## 5. Where 110.5° comes from, and why not 98.9°

### The simple (but slightly wrong) picture: 98.9°

One way to estimate the lag is to treat the slip controller and the actuator as
**two separate delays in a row**, like two slow pipes connected end to end, and
add up their delays:

| Piece | Phase at 15 rad/s |
|---|---|
| Slip controller, c/(s + c) | 56.3° lag |
| Actuator, 1/(1 + τ_a s) | 50.2° lag |
| High-pass filter (gives a small lead) | −7.6° |
| **Total** | **98.9°** |

### What actually happens: 110.5°

The actuator is not *after* the slip controller. It is **inside its feedback loop**:

```
slip target --> [slip controller] --> [actuator lag] --> [wheel] --> actual slip
                       ^                                                   |
                       |__________________ measured slip __________________|
```

The controller decides a torque, the actuator delivers it late, the wheel
responds, and the controller reacts to that late response, which feeds back into
the next decision.

Think of a shower with a long pipe. You turn the knob, the water temperature
changes only after a delay, and you keep turning the knob based on what you
feel. Because the delay is inside your own correction loop, you tend to
**overshoot and wobble**. The system no longer behaves like two simple delays. It
behaves like a **spring that bounces**.

Mathematically the loop becomes a second-order (bouncy) system:

```
λ / λ_ref = c / (τ_a·s² + s + c)
```

With c = 10 and τ_a = 0.08 s:

* Natural "bounce" frequency ωn = √(c/τ_a) ≈ **11.2 rad/s**
* Damping ratio ζ = 1 / (2√(c·τ_a)) ≈ **0.56** (somewhat bouncy)

Our wiggle is at **15 rad/s, faster than the bounce frequency**. Pushing a spring
faster than its natural frequency makes it lag a lot more, since it can't keep up.
So the real lag at 15 rad/s is **118.1°**, not 106.5°. Subtracting the 7.6°
high-pass lead gives:

> **φ = 118.1° − 7.6° = 110.5°**

### Simulation check (nominal case, τ_a = 0.08 s)

| Controller | Reaches 1 m/s | Stop time | Stop distance | Friction use | Slip-estimate error |
|---|---|---|---|---|---|
| Uncompensated (φ = 0) | no | 10 s (timed out) | 194.9 m | 40.2 % | 0.114 |
| φ = 98.9° (two separate delays) | yes | 4.71 s | 89.6 m | 87.5 % | 0.023 |
| **φ = 110.5° (loop model)** | yes | **4.62 s** | **86.8 m** | **89.2 %** | **0.018** |

Both values are within the ±90° window, so both work. The loop-model value is
slightly better on every metric, which is why the project uses **110.5°**.

## 6. The math, for the report

Linearising the feedback-linearised slip loop with a first-order actuator:

$$
\dot\lambda \approx -\frac{c}{1+\tau_a s}(\lambda-\lambda_{\text{ref}})
\quad\Rightarrow\quad
T(s)=\frac{\lambda}{\lambda_{\text{ref}}}=\frac{c}{\tau_a s^2+s+c}.
$$

The static friction map μ(λ) adds no phase. The high-pass filter is
$H(s)=s/(s+\omega_h)$. The demodulation phase is the total lag at the dither
frequency:

$$
\varphi=-\angle\big[T(j\Omega)\,H(j\Omega)\big]
=\Big(180^\circ-\arctan\frac{\Omega}{c-\tau_a\Omega^2}\Big)\Big|_{c-\tau_a\Omega^2<0}
-\Big(90^\circ-\arctan\frac{\Omega}{\omega_h}\Big).
$$

With c = 10 s⁻¹, τ_a = 0.08 s, Ω = 15 rad/s, ω_h = 2 rad/s:
$c-\tau_a\Omega^2 = -8$, so $\angle T = -(180^\circ - 61.9^\circ) = -118.1^\circ$,
$\angle H = 7.6^\circ$, giving **φ = 110.5°**.

The ES averaged gradient estimate is
$\bar\xi \approx \tfrac{a}{2}\,|T H|\,\mu'(\hat\lambda)\cos(\varphi_{\text{true}}-\varphi)$,
which has the correct sign whenever $|\varphi_{\text{true}}-\varphi|<90^\circ$.

Limitations: the model treats the friction-curve feedback into the wheel
dynamics as slowly varying and ignores the ES low-pass filter and torque limits.
It is an approximation, which is why the result is checked in simulation.

## 7. What if the actuator lag is not exactly 0.08 s? (lag uncertainty)

In a real car the actuator speed varies (temperature, wear, fluid). The script
keeps φ = 110.5° (designed for 0.08 s) and varies the **true** lag:

| True lag (× assumed) | True phase | Phase error with φ = 110.5° | Friction use (v ≥ 5 m/s) | Stop distance |
|---|---|---|---|---|
| 0.25× (0.02 s) | 62° | 48° | 94 % | 78 m |
| 0.5× (0.04 s) | 79° | 32° | 92 % | 81 m |
| 1× (0.08 s) | 110.5° | 0° | 88 % | 87 m |
| 1.5× (0.12 s) | 131° | −20° | 79 % | 96 m |
| 2× (0.16 s) | 142° | −32° | 69 % | 105 m |
| 3× (0.24 s) | 154° | −43° | 62 % | 119 m |

The phase error stays inside ±90° everywhere, so the ES direction is always
correct. Yet performance still drops for slow actuators. The reason is the inner
loop itself: as τ_a grows, the "spring" gets bouncier (ζ falls from 0.56 to 0.40
at 2× and 0.32 at 3×). The slip oscillates, overshoots past the peak, and the
wheel briefly locks. **A better φ cannot fix that.** Even using the exact true
phase does not help at 2–3×. The fix would be a gentler inner loop (smaller c).

**Rule of thumb:** if unsure, design φ for the **slowest** actuator you expect.
Over-estimating the lag costs almost nothing. Under-estimating it hurts.
