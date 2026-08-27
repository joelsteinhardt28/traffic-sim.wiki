An agent is a moving entity in the simulation. It has a logical and a visual component.

## Agent Speed

An agent moving along a street determines its own speed based on the curvature of this path. It only applies this calculated speed, if the speed limit set for that street segment is higher, that is, the agent will not move faster than the designated speed restriction. 

The curvature is computed as follows for a curve with first derivatives $x'$, $y'$ and second derivatives $x''$, $y''$:

$$\kappa = \frac{\|x'y'' - y'x''\|}{(x'^2 + y'^2)^{3/2}}$$

With the turning radius $r = 1/\kappa$, the maximum comfortable speed for the agent is $v_{max} = \sqrt{\mu g r}$ with gravity $g$ and friction coefficient $\mu$.