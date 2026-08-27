An agent is a moving entity in the simulation. It has a logical and a visual component.

An agent moving along a path determines its own speed based on the curvature of this path. It applies this speed if it is smaller than the speed limit set for that street segment, that is, it will not drive faster than the designated speed restriction.

For a curve with first derivatives $x'$, $y'$ and second derivatives $x''$, $y''$, the curvature is computed as

$$$
\kappa = \frac{\|x'y'' - y'x''\|}{x'^2 + y'^2)^{3/2}}
$$$

With the turning radius $r = 1/\kappa$, the maximum comfortable speed for the agent is $v_{max} = \sqrt{\mu g r} with gravity $g$ and friction coefficient $\mu$.