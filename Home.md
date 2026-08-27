# Agent & CurveViewer Architecture & API Reference

Welcome to the **Traffic Simulator** developer documentation for the [`Agent`](file:///home/joel/Documents/dev/traffic-sim/include/Agent.hpp#L12) and [`CurveViewer`](file:///home/joel/Documents/dev/traffic-sim/include/CurveViewer.hpp#L25) subsystems.

---

## 1. System Overview & Architecture

The simulator is built with a modular architecture that cleanly separates spline mathematics, vehicle kinematics, and interactive rendering:

```mermaid
graph TD
    subgraph Math ["Mathematical Foundation"]
        CBC["CubicBezierCurve<br/>(de Casteljau, 1st & 2nd Deriv)"]
        CBS["CubicBezierSpline<br/>(Multi-Segment Continuous C1)"]
    end

    subgraph Simulation ["Kinematics & Dynamics"]
        AG["Agent<br/>(Physical Arc-Length, Lookahead Braking)"]
    end

    subgraph UI ["Interactive Editor & Runtime"]
        CV["CurveViewer<br/>(Dual-Mode: Creation / Simulation)"]
    end

    CBC --> CBS
    CBS --> AG
    CBS --> CV
    AG --> CV
```

* **[`CubicBezierSpline`](file:///home/joel/Documents/dev/traffic-sim/include/curves.hpp#L34)**: Provides $C^0$/$G^1$ continuous piecewise cubic Bézier curves, evaluating global coordinates, tangent vectors ($B'(t)$), and 2nd derivatives ($B''(t)$).
* **[`Agent`](file:///home/joel/Documents/dev/traffic-sim/include/Agent.hpp#L12)**: Simulates an autonomous vehicle moving along the spline using physical arc-length parameterization, lookahead curve-detection, and curvature-based braking.
* **[`CurveViewer`](file:///home/joel/Documents/dev/traffic-sim/include/CurveViewer.hpp#L25)**: SFML-based visual environment supporting interactive curve creation/editing and real-time agent simulation with telemetry HUD.

---

## 2. The `Agent` Class

### 2.1 Overview & Responsibilities
The [`Agent`](file:///home/joel/Documents/dev/traffic-sim/include/Agent.hpp#L12) class models an individual vehicle with realistic kinematics. It inherits from `sf::Drawable`, allowing direct rendering to any SFML `sf::RenderTarget`.

### 2.2 Physical Arc-Length Parameterization
Because Bézier curves are parameterized non-linearly with respect to Euclidean distance, stepping parameter $t$ by a constant $\Delta t$ causes non-uniform physical speed. To maintain uniform physical speed $v_{\text{current}}$ (in $\text{px/frame}$):

$$\Delta t_{\text{step}} = \frac{v_{\text{current}}}{\|B'(t)\| \cdot N}$$

where:
* $\|B'(t)\|$ is the magnitude of the segment's tangent vector at local parameter $t_{\text{local}}$.
* $N$ is the total number of segments in the spline ([`spline.getSegmentCount()`](file:///home/joel/Documents/dev/traffic-sim/include/curves.hpp#L55)).

### 2.3 Lookahead Braking & Curvature Kinematics
To navigate bends safely without flying off or decelerating abruptly inside a turn, the agent uses a **lookahead mapping**:

```mermaid
sequenceDiagram
    participant Agent as Agent (at t)
    participant Spline as CubicBezierSpline
    
    Agent->>Spline: evalTangent(t)
    Spline-->>Agent: B'(t)
    Note over Agent: Compute Lookahead: Δt = L / (|B'(t)| * N)
    Agent->>Spline: evalTangent(t + Δt), evalSecondDerivative(t + Δt)
    Spline-->>Agent: B'(t_ahead), B''(t_ahead)
    Note over Agent: Calculate κ(t_ahead) & v_max = sqrt(μg / κ)
    Note over Agent: Interpolate currentSpeed → v_max (Accel/Brake)
    Note over Agent: Step t += (currentSpeed / |B'(t)|) / N
```

1. **Lookahead Parameter Offset**:
   Given a set physical lookahead distance $L$ ([`lookaheadDistance`](file:///home/joel/Documents/dev/traffic-sim/include/Agent.hpp#L81) $= 80\text{ px}$):
   $$\Delta t = \frac{L}{\|B'(t)\| \cdot N}, \quad t_{\text{ahead}} = (t + \Delta t) \pmod{1.0}$$

2. **2D Curvature Calculation**:
   The curvature $\kappa$ at $t_{\text{ahead}}$ is computed from the 1st and 2nd derivatives:
   $$\kappa = \frac{|x' y'' - y' x''|}{\|B'(t)\|^3}$$

   To prevent premature acceleration while still inside a turn, the agent evaluates the effective curvature:
   $$\kappa_{\text{eff}} = \max\big(\kappa(t_{\text{ahead}}),\, \kappa(t)\big)$$

3. **Maximum Safe Speed Determination**:
   From lateral friction limits ($v^2 / R \le \mu g$ where $R = 1/\kappa$):
   $$v_{\text{max}} = \max\Big(v_{\text{min}},\, \min\big(v_{\text{desired}},\, \sqrt{\mu g \cdot R}\big)\Big)$$

4. **Speed Interpolation**:
   The agent smoothly adjusts its speed each frame using fixed acceleration and deceleration rates:
   $$\text{currentSpeed} \leftarrow \begin{cases} 
   \min(v_{\text{max}},\, \text{currentSpeed} + a) & \text{if } \text{currentSpeed} < v_{\text{max}} \\ 
   \max(v_{\text{max}},\, \text{currentSpeed} - d) & \text{if } \text{currentSpeed} > v_{\text{max}} 
   \end{cases}$$

### 2.4 API Reference

#### Constructors
```cpp
explicit Agent(float desiredSpeed = 5.0f,
               const sf::Vector2f& size = sf::Vector2f(32.0f, 16.0f),
               const sf::Color& color = sf::Color(255, 50, 50));

Agent(float initialT, float desiredSpeed,
      const sf::Vector2f& size = sf::Vector2f(32.0f, 16.0f),
      const sf::Color& color = sf::Color(255, 50, 50));
```

#### Kinematic & Dynamics Methods
| Method | Description |
| :--- | :--- |
| `void update(const CubicBezierSpline& spline)` | Performs lookahead calculation, updates speed, advances $t$, and positions/orients the sprite. |
| `void reset()` | Resets $t = 0.0$ and restores initial cruising speed. |
| `float calculateCurvature(const sf::Vector2f& d1, const sf::Vector2f& d2) const` | Computes curvature $\kappa$ from first and second derivative vectors. |
| `float calculateMaxCorneringSpeed(float curvature) const` | Calculates safe speed limit $v_{\text{max}}$ for a given curvature. |

#### Accessors & Mutators
| Getter | Setter | Description |
| :--- | :--- | :--- |
| `float getT() const` | `void setT(float t)` | Progress parameter along spline $[0.0, 1.0]$. |
| `float getCurrentSpeed() const` | `void setCurrentSpeed(float s)` | Instantaneous physical speed ($\text{px/frame}$). |
| `float getDesiredSpeed() const` | `void setDesiredSpeed(float s)` | Straight-line cruising speed target ($\text{px/frame}$). |
| `float getLookaheadDistance() const` | `void setLookaheadDistance(float d)` | Physical lookahead distance $L$ ($\text{px}$). |
| `float getAcceleration() const` | `void setAcceleration(float a)` | Acceleration rate per frame ($\text{px/frame}^2$). |
| `float getDeceleration() const` | `void setDeceleration(float d)` | Braking deceleration rate per frame ($\text{px/frame}^2$). |
| `float getFrictionCoeff() const` | `void setFrictionCoeff(float mu)` | Lateral grip coefficient $\mu g$. |
| `float getMinSpeed() const` | `void setMinSpeed(float s)` | Minimum speed floor in tight curves ($\text{px/frame}$). |
| `const sf::Vector2f& getPosition() const` | `void setPosition(const sf::Vector2f& p)` | 2D world position. |
| `float getRotation() const` | `void setRotation(float angle)` | Heading angle in degrees. |

---

## 3. The `CurveViewer` Class

### 3.1 Overview & Dual-Mode Design
[`CurveViewer`](file:///home/joel/Documents/dev/traffic-sim/include/CurveViewer.hpp#L25) provides an interactive environment with a strict separation between **Curve Creation** and **Agent Simulation**:

* **`ViewerMode::CurveCreation`**: Dedicated to placing, dragging, and adjusting spline control points and visualizing control polygons and tangents.
* **`ViewerMode::Simulation`**: Dedicated to running, inspecting, and tuning agent traffic flow along the constructed roadway.

### 3.2 Keybindings & Controls

| Input | Mode | Action |
| :--- | :--- | :--- |
| **`Tab`** / **`M`** | All | Switch between **Curve Creation** and **Simulation** modes |
| **`Left-Click` (Canvas)** | Curve Creation | Place new control point |
| **`Left-Click & Drag`** | All | Move / adjust existing control point in real-time |
| **`Z`** / **`Backspace`** | Curve Creation | Undo / remove last control point |
| **`C`** / **`Delete`** | Curve Creation | Clear all control points |
| **`D`** | All | Load sample Bézier spline demo loop |
| **`P`** | Curve Creation | Toggle control polygon visibility |
| **`T`** | Curve Creation | Toggle tangent vector visualization |
| **`Space`** / **`S`** | All | Start / Pause simulation |
| **`R`** | Simulation | Reset agent to start of spline ($t = 0$) |
| **`Up`** / **`Down`** (`+` / `-`) | Simulation | Increase / decrease agent cruising speed |
| **`F11`** / **`F`** | All | Toggle fullscreen mode |
| **`H`** / **`F1`** | All | Toggle HUD overlay |
| **`Escape`** | All | Exit application |

### 3.3 Rendering & Subsystem Pipelines

```mermaid
graph LR
    subgraph Update ["Update Cycle (Clock dt)"]
        U_Check["simulationRunning && hasSpline?"]
        U_Sim["agent.update(spline)"]
        U_Check -- Yes --> U_Sim
    end

    subgraph Render ["Render Cycle (60 FPS)"]
        R_Clear["window.clear()"]
        R_Curve["renderCurveElements()<br/>- Polygon<br/>- Roadway Spline<br/>- Tangents<br/>- Control Points"]
        R_Sim["renderSimulationElements()<br/>- window.draw(agent)"]
        R_HUD["drawHUD()<br/>- Mode Banner<br/>- Telemetry (t, speed, heading)<br/>- Controls"]
        R_Disp["window.display()"]
        
        R_Clear --> R_Curve --> R_Sim --> R_HUD --> R_Disp
    end
```

---

## 4. Usage Example

```cpp
#include "CurveViewer.hpp"

int main() {
    // Launch CurveViewer with fullscreen enabled
    CurveViewer viewer(true, "Traffic Flow Simulation - Bézier Curve Viewer");
    viewer.run();
    return 0;
}
```
