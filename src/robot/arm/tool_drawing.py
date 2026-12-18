"""Dimensioned tool interface, viewed from +X. Numbers follow the mating coupon."""

import math

from robot.arm import bowden, catalog, fairlead, tool, tripod


def drawing(arm):
    t = arm.tripod
    blank = tool.blank(arm)
    bolt = catalog.load().bolts["m3"]
    # Front view. Geometry maps from SI to drawing units around the datum.
    scale = 5

    def mm(x):
        return round(x * 1000, 3)

    def point(y, z):
        return 340 + scale * mm(y), 400 - scale * mm(z)

    half = mm(blank.bounds[1][0])
    edge = half * scale
    pitch = mm(t.pattern)
    h = pitch * scale / 2
    socket = mm(t.socket_od) / 2
    # A bounding sphere about each seated bead includes a tilted knot and
    # running clearance, independent of the direction of the free span.
    diameter, height = t.knot
    envelope = math.hypot(fairlead.land(t) + height, diameter / 2) + t.clearance
    keepout = math.ceil(mm(envelope) * 10) / 10
    overhang = mm(t.anchor + t.plate + fairlead.rise(t) - tool.face(t)) + keepout
    holes = []
    for eye in tripod.eyes(arm):
        x, y = point(*eye)
        holes.append(
            f'<circle cx="{x}" cy="{y}" r="{scale * keepout}" fill="#f5efdd" stroke="#966211" stroke-width="1.5" stroke-dasharray="4 3"/>'
        )

    for i, hole in enumerate(blank.holes):
        x, y = point(*hole.at)
        color = "#966211" if i == 4 else "#126380"
        holes.append(
            f'<circle cx="{x}" cy="{y}" r="{scale * mm(hole.diameter) / 2}" fill="white" stroke="{color}" stroke-width="2.5"/>'
        )
    # Show the clamp holes as a separate pattern on the receiver behind the tool.
    for hole in bowden.holes(arm):
        y, z = point(*hole.at)
        holes.append(
            f'<circle cx="{y}" cy="{z}" r="{scale * mm(hole.diameter) / 2}" fill="white" stroke="#c14a19" stroke-width="2"/>'
        )
    rows = []
    for i, ((depth, y, z), station) in enumerate(
        zip(bowden.tangents(arm)[0], tool.PORTS, strict=True)
    ):
        x, v = point(y, z)
        holes.append(
            f'<circle cx="{x}" cy="{v}" r="{scale * socket}" fill="#fce1cd" stroke="#c14a19" stroke-width="2"/><text x="{x}" y="{v + 6}" class="mid">{station}</text>'
        )
        rows.append(
            f'<text x="702" y="{457 + 31 * i}" class="number">{station}   {mm(depth - tool.face(t)):+5.1f}   {mm(y):+7.3f}   {mm(z):+7.3f}   {t.outlet_angles[i]:+4g}°</text>'
        )
    top = 400 - h
    left = 340 - h
    return f"""<svg xmlns="http://www.w3.org/2000/svg" width="1100" height="755" viewBox="0 0 1100 755">
<title>Tool blank and wrist outlet centres in millimetres</title>
<style>
text {{font:16px system-ui,sans-serif;fill:#183347}}
.heading {{font-size:22px;font-weight:650}}
.label {{font-size:14px;fill:#43697a;letter-spacing:1px}}
.mid {{text-anchor:middle;font-weight:650}}
.number {{font:16px monospace;white-space:pre}}
.dim {{stroke:#326678;stroke-width:1.3;fill:none}}
</style>
<rect width="1100" height="755" fill="#fff"/>
<rect width="1100" height="85" fill="#15334a"/>
<text x="42" y="52" style="font-size:28px;font-weight:bold;fill:white">Wrist tool interface</text>
<text x="1058" y="49" text-anchor="end" style="fill:white">TRIAL   /   mm   /   VIEW FROM TOOL</text>
<path d="M656 116V700" stroke="#cbd9dd"/>
<text x="42" y="128" class="label">LOOKING ALONG −X</text>
<circle cx="340" cy="400" r="{mm(t.radius) * scale}" class="dim" stroke-dasharray="5 6" opacity=".45"/>
<rect x="{340 - edge}" y="{400 - edge}" width="{2 * edge}" height="{2 * edge}" rx="{mm(blank.corners) * scale}" fill="#dfeff5" stroke="#126380" stroke-width="2.5"/>
<path d="M90 400H590 M340 165V605" class="dim" stroke-dasharray="10 4 2 4"/>
<text x="599" y="405">+Y</text><text x="399" y="174">+Z</text>
<path d="M{left} {top}V244 M{340 + h} {top}V244 M{left} 254H{340 + h} M{left} {top}H188 M{left} {400 + h}H188 M198 {top}V{400 + h}" class="dim"/>
<text x="340" y="242" class="mid">{pitch:g}</text><text x="180" y="400" class="mid" transform="rotate(-90 180 400)">{pitch:g}</text>
<path d="M340 {400 + h}L413 575H520" fill="none" stroke="#966211" stroke-width="1.5"/>
<text x="422" y="569" style="fill:#855300">Ø{mm(blank.holes[-1].diameter):g} key</text>
<text x="354" y="390" class="label">0, 0</text>
{"".join(holes)}
<text x="698" y="140" class="heading">Mating plate</text>
<text x="698" y="179">{2 * half:g} square  ·  R{mm(blank.corners):g} corners  ·  {mm(t.adapter):g} thick</text>
<text x="698" y="209">4 × Ø{mm(bolt.clearance):g} through  ·  M3 × {mm(tool.mount_length(t)):g} screws</text>
<text x="698" y="239">M3 locating screw at (0, −{pitch / 2:g})</text>
<text x="698" y="269">Tip projects {mm(tool.key_length(t) - t.plate - t.stand):g} beyond the face.</text>
<text x="698" y="299">Face at X = +{mm(tool.face(t)):g} from wrist centre</text>
<text x="698" y="329">4 × plain spacers, {mm(t.stand):g} long  ·  rear nuts</text>
<text x="698" y="364" class="heading">Outlets  ·  clockwise from +X</text>
<text x="702" y="414" class="number">BANK    X        Y        Z        XY</text>
<path d="M698 427H1052" stroke="#a6bbca"/>
{"".join(rows)}
<text x="698" y="560">X from tool face  ·  replaceable stops</text>
<text x="698" y="584" class="label">Pairs of Ø{mm(catalog.load().bolts["m2"].clearance):g} holes  ·  {mm(t.stop_pitch):g} apart along Z  ·  on receiver</text>
<text x="698" y="614" class="heading">Optional power and CAN</text>
<text x="698" y="650">Reserve {mm(t.mcu[1]):g} × {mm(t.mcu[2]):g} behind the upper edge.</text>
<text x="698" y="679">Keep access from +Z clear.</text>
<text x="42" y="652">3 × wrist stopper keep-outs on R{mm(t.radius):g} at 120° intervals</text>
<text x="42" y="681">Reserve R{keepout:g} around each station to X +{overhang:.1f} from the tool face.</text>
<text x="42" y="731" class="label">REFERENCE ONLY   /   USE THE 1:1 DXF FOR THE DRILL PATTERN</text>
</svg>
"""
