# Ribbed TPU finger with internal curl tendon

Run `mise run ribbed` to rebuild [the pinch and cutaway](../build/ribbed/inspection.glb),
[open hand](../build/ribbed/open.glb) and [pinch alone](../build/ribbed/pinch.glb).
In SolidCraft use Front to see the rib pattern. Sizes live in `[paddle.ribs]`
in [arm.toml](../src/robot/arm/arm.toml). **HOLD fabrication and powered use.**

## Installed on Trio

The [main assembly](trio.md#main-arm-fit-assembly) uses the 12 mm pin advance.
The keyed frame has pockets for the two UVC root sockets and clearance
around the wrist knots. Both UVC cameras and the forearm depth camera use
the new pinch reference. The standalone study omits these mounting reliefs.

The modeled tool adds about 92 g before mounting hardware and cameras.
This sums the solid PETG frame and drums, steel pins, TPU, internal braid
and stopper envelopes at nominal density. Newton fixes the return strips
in their open shape and moves each rigid paddle about its pin. The CAD
snapshot shows the strips wrapped at pinch. No return stiffness or TPU
deformation is inferred from the earlier study.

The trigger moves both hinges from 50° open to −13.58° at first contact.
The pair shares one hinge. The third winch remains installed and unused.
The two simulated position drives use the drum ratios and nominal series
stiffness. Their torque is not a prediction of grip force. The housings
end at the wrist outlets, with a gap to the internal lines.

**HOLD fabrication and powered use.** Resolve inlet guides, fork equalization,
stopper and axle retention, return anchoring, fastener access and strength
around the reliefs. Verify alignment, loaded clearance and return on the bench.

## One tapered shell per branch

Keep the [two hinged paddles](paddle.md), return tails and soft palm. Replace
each separate tip bend region and hollow capsule with a 52 mm tapered body.
The profile drops from 19 to 8 mm deep, with a flat gripping face, 1.6 mm
skins, four inclined 1.2 mm ribs and a hollow nose. Pressing on the face
can tilt the ribs and move the back skin. The fork is one piece at the
heel with a 1 mm slit between its two branches. The section above the
assembly is a sliced copy of the thumb at the same scale.

## Where the force goes

The yellow 2 mm braid departs an 8 mm pitch circle, then a 9 mm radius
reverse curve leads into a row of 2.8 mm holes. These run through the
shoulder, ribs and terminal wall. The gaps between ribs stay open so the
guide does not become another longitudinal stiffener. The straight bore
axis is 5 mm behind the gripping face. The line stops 17 mm short of the
nose, leaving the leading edge free to compress.

Feed from the root through each web into the 7 × 6 mm side window.
Pull the tail out sideways and seat a stopper against the 3.2 mm wall
on the root side of the window. Orange shows a 5 mm diameter by 5 mm
long allowance for the stopper. Confirm the actual knot fits, leaves
room for the tail and resists pull-through and tearing. No screw or
clamp is modeled there.

## What the fit check establishes

The straight fingers touch near the ends with both hinges rotated
13.58° inward from parallel. The meshes have about 0.39 mm minimum radial
clearance to the nominal braid. The exporter checks intersections and
connectivity before writing the meshes. It shows only the line downstream
of each drum tangent. The inlet path, guides around the drums, equalizer,
splay routing and retention still need detail design.

This assumes straight, unloaded TPU throughout. Under pull the line may
take a shorter path between ribs, rub the hole edges or collapse the
contact skin. The actual bending axis depends on the section and loading.
The thin lateral webs are relieved for the new line, and the tip no
longer has the original discrete bend zone. Do not transfer the earlier
spring rates, splay, curl, fist clearance or force estimates to this hand.
Check a hand-pulled coupon for sliding, contact shape, return and wear
before choosing the rib angle and routing offset.
