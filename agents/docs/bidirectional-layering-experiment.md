# Bidirectional complete-layer experiment

Research experiment for the actual FaceTag slicing model, 30 October 2026.

**Status: actual-geometry experiment, nine runs and independent height/pipe audits complete.**
**Primary acceptance is fidelity of the final extruded/pipe surface to the input
block, ahead of height uniformity.** The current prototype guards complete
sections and TCP heights; it does not hard-certify the swept elliptical bead
envelope. Measured crest, wall and corner errors do not establish a near-match pass.

The final joint run made three very small accepted updates and did not solve the
actual model's height problem: 195 final TCP gaps still violate the 6–12 mm band
with the configured 0.05 mm allowance. The prototype tests shared cap-to-cap
coupling; it does not implement the entire proposed bidirectional algorithm.
Academic novelty has not been verified; this is a design synthesis for this
repository.

## Question and scope

Can a coupled complete-layer solve keep the final pipe surface close to the
input block and, within that requirement, make fabrication gaps more uniform
under the same computational budget? Preserve both contact caps, every required
component and the existing print-path rules.

The source boundary is fixed. Layers may move on their permitted source-wall
supports; the experiment does not authorize outward deformation, deletion of
bracing, independent normal tilting or fabricated support. The Harmonic field
supplies an initial family and regularity. Its gradient magnitude is not the
final height measurement.

The intended distinction from a one-direction local correction is shared
representation and computation across all layers: initialize from both ends,
couple adjacent layers through explicit contacts and solve the cap-to-cap
mismatch globally. Merely restating the existing ray-height constraint with
explicit contact variables would not demonstrate that distinction.

## Evidence and reproducibility

The experiment uses the user's actual `example_facetags_3-6.usda`, rather than a
substitute geometry. The new experiment independently confirmed SHA-256
`C33E98DBF1E0753EAE1C3CFDC4E1FA8CB5EA3985EE947F03F8187510122B5603`.

Input: `\\zaha-hadid.com\Data\Projects\4163_Carbcomn\4163_Codex\shared-assets\slicer_inputs\example_facetags_3-6.usda`.
It is authored with `metersPerUnit=0.001`, Z up; all report distances are imported
millimetres. The baseline section stack bounds are `(87.073,506.571,0)` to
`(689.145,866.239,690.988)` mm. Audit indexing is 62 complete sections and 61 TCP
layers, each checked against its preceding section.

Effective input settings: nominal height 8 mm; physical band 6–12 mm with a
separate 0.05 mm allowance; field cells 2 mm; two boundaries with widths 60/40 mm;
bracing width 40 mm; outer sampling 10 mm; inner nominal steps 20 mm; angle
threshold 165 degrees; seam offset/size 40/20 mm. Harmonic equalization uses two
iterations and ARAP ten. The legacy surface-height optimizer is disabled in the
experiment adapter. No source geometry/settings are rewritten by the runner.

Tests run on an Intel Xeon W-2255 at 3.70 GHz, 10 physical/20 logical cores,
fixed 20 OpenMP threads. Repetitions are sequential, without concurrent team
benchmarks; they are warm-process/cache repetitions, not independent cold boots.
Compact evidence is saved beside this report in
[data/bidirectional-measurements.json](data/bidirectional-measurements.json) and
[data/bidirectional-source-manifest.json](data/bidirectional-source-manifest.json).
The manifest records exact file/binary SHA-256 values, tracked diff identities
and repository heads: Alice2 `32399a47`, Toolsets `c74cb29f`, Core `e52676cf`.
HEAD alone does not reproduce this uncommitted experiment; the recorded source
files and matching working changes are required.

## Contact equations and broader proposal

Write a complete section as `S_k(u; x)`, with material coordinates `u` and shared
controls `x`. The bottom and top cap geometry is fixed. For a material point
`p_k`, the previous complete-section contact is the first positive ray hit:

```text
q_(k-1) = S_(k-1)(beta; x)
p_k - q_(k-1) = h_k n_k,  h_k > 0,  ||n_k|| = 1
```

The fabrication normal `n_k` comes from current geometry and points toward
increasing layers. Source/tetrahedral outward cap winding remains unchanged.
Neither the normal nor the hit `beta` can be chosen independently to manufacture
a desired gap. Linearization includes both sections, hit motion and normal motion:

```text
delta r = delta p_k - S_x delta x - S_beta delta beta
        - n_k delta h_k - h_k delta n_k
delta n = (I - n n^T) delta a / ||a||
```

Here `a` is the raw geometry normal. Contact coordinates are eliminated through
the ray-height derivative. First-hit triangle changes are nonsmooth; local finite
differences are checked within the same active triangle, with separate
multiple-hit and unsupported-ray controls.

**The contract is a ray to the previous complete section, not deposited
bead-solid or footprint support.** A hit does not establish full bead support.
Likewise, a valid complete section inside the source part does not guarantee
that a bead of finite width/height swept along its path stays close to the part's
outer surface. Section containment and pipe-envelope fidelity are distinct.

The broader proposal compares ideal equal-height propagation from both caps and
distributes the mismatch globally. That shooting initializer is not implemented.
Composing actual first-hit maps down to the bottom would be a tautology, not an
independent closure test. The prototype isolates simultaneous fixed-cap coupling.
An adaptive material atlas, multigrid and deposited-footprint constraints remain
research steps. A local residual is not proof of actual-geometry infeasibility.

## Implemented prototype and remaining proposal

The isolated prototype and test harness are separate from the existing runnable
workflow. The Toolsets API is `zTsBidirectional::optimize`; the Alice2 adapter is
`alice2::slicing::BidirectionalExperiment`, a Harmonic-derived experimental path.
Existing Harmonic and Heat/Geodesic UI modes retain their own behavior.

The implemented displacement basis is bilinear on a common 4 by 4 material grid
and piecewise linear across 12 temporal controls. Both cap weights are zero.
Thus the default reduced system contains **192 vector-valued controls, or 576
scalar unknowns**, rather than one independent displacement per mesh vertex:

```text
delta p_(k,i) = T_(k,i) sum_(a,b) phi_a(u_(k,i)) psi_b(k) c_(a,b)
```

`T` restricts permitted boundary motion to the source wall/crease tangents.
The spatial basis uses material UV coordinates when usable, with a projected
cap-coordinate fallback. Connectivity and source-boundary identity remain fixed;
each trial checks caps, tagged wall support, finite transported UV, triangle
orientation, self-intersection and adjacent-section intersection.
The final version also retains connected coplanar source-patch identity and
restricts vertices at noncoplanar source seams to their shared crease. This
geometric identity is finer than a semantic FaceTag.

Material guides are located once on source triangles and keep their source
barycentric weights during trial evaluation. Their normals are reconstructed
from current geometry. The ray hit on the preceding section is recomputed.
The contact derivative includes motion of that section and of the current
normalized normal; trials do not transport guides by a new nearest-point
projection.
Basis weights use seed UV coordinates, while accepted output UV is resampled
from the original tetrahedral field. Full consistency between those two
transports remains a modelling limitation; local contact derivative checks do
not certify the complete remapping chain.

For guide `i`, the actual objective is the fixed initial target dual-edge-length
weighted score

```text
E = sum_i w_i [(h_i - 8)^2 + 10 v(h_i)^2] / sum_i w_i
v(h) = max(0, 6 - h, h - 12)
```

The nominal 8 mm and band endpoints are replaced by the effective settings when
different. This is a weighted least-squares objective with a band penalty, not a
lexicographic minimax solver. Spatial/temporal smoothness and damping regularize
the update system. The reported RMS and maximum deviation remain distinct
diagnostics.

The reduced normal equations are currently assembled as a dense matrix, then
converted to sparse storage for `Eigen::SimplicialLDLT`. Numeric factorization is
performed per iteration. This prototype tests coupling at a modest reduced size;
it does not establish asymptotically banded assembly or multigrid performance.
`JointSolve=false` is the matched temporal-block ablation: it uses the same
guides, objective and basis but discards cross-temporal off-diagonal matrix
blocks. It is not the legacy production optimizer.

The defaults are 32 iterations, a soft 10,000 ms correction deadline, maximum
step 2 mm, displacement budget 24 mm, smoothness 0.01 and damping 0.0001. These
are also the values used in the actual-model tests.
Time is checked at operation boundaries, and final reconstruction/validation is
reported separately from correction.

| Component | Required evidence | Status |
| --- | --- | --- |
| Shared complete-stack controls | Bilinear spatial grid and shared piecewise-linear temporal basis | Implemented and measured |
| Both caps fixed in one system | Zero cap displacement weights and trial cap checks | Implemented |
| Ideal two-ended offset shooting | Forward/backward predictions and mismatch initialization | Not implemented |
| Moving contact and normal coupling | Fixed material-source barycentrics, fresh first hit, geometry-normal derivative | Implemented; native checks pass |
| Global reduced solve | Joint normal equations and sparse LDLT after dense assembly | Implemented and measured |
| Matched temporal-block ablation | Same rows/objective, cross-temporal blocks removed | Implemented and compared |
| Adaptive material atlas / multigrid | Curved atlas adaptation and layer-direction coarse hierarchy | Not implemented |
| Deposited-bead footprint support | Actual printed-solid support rather than complete section | Not implemented |
| Hard final pipe-envelope constraint | Swept elliptical bead surface against input block | Not implemented; sampled final audit completed |
| Complete geometry and final paths | Independent component/FaceTag/bracing audit | Verified below |
| Actual height improvement | Full-target and chord audit against matched baseline | Measured; negligible improvement |
| Alice2 display | Actual rendered output and production ellipse-loft pipes | Captured and verified |

An isolated analytic solver passing controls is useful evidence but is not an
actual-model success. Applying a candidate to the real model also does not imply
that full geometry, final TCP gaps or robot chords meet the requirements.

## Comparison design

The analytic falsification control is a planar stack with a known equally spaced
solution and long-wave distortion, tested at 64/128 intervals. Compare joint and
temporal-block solves with the same objective, basis, guides, constraints and
budgets; report both errors and work. Curved offsets, incompatible caps,
moving-normal/previous-support derivatives and multiple-hit controls test the
physical formulation independently of production path rebuilding.

On the actual geometry, keep the same initial layer count, threads, controls and
correction limits for joint versus temporal-block comparisons. The unchanged
complete-component Harmonic seed is a practical baseline, not a same-objective
optimization competitor. Report first/repeated wall times individually. A known
analytic solution is not evidence that actual geometry meets fabrication bounds.

## Audit definitions

**Acceptance order:** final outer pipe-envelope fidelity and preservation of the
part/components first; supported, nonintersecting paths and valid metadata next;
height bounds/uniformity and computational cost within those geometric limits.
A better height score does not compensate for a worse exterior shape. The user's
"almost matches" has no numerical envelope tolerance yet, so measured distances
must be shown without inventing a pass threshold.

The final pipe audit must use actual elliptical profiles, widths, heights and
frames. Separate outward overshoot from inward recession/uncovered wall, show
distribution and worst location, and distinguish wall, caps and corners.
Compare the external source-wall-facing envelope with the source side wall;
intended internal bracing and inward bead faces are not exterior shape errors.
Layerwise elliptical scallops are intrinsic surface texture, distinct from a
gross envelope change. Both their amplitude and larger-scale drift remain
visible; no smoothing of the reference or rendering should hide either. Width,
corner joins, end caps and chord interpolation can affect this audit even when
TCP positions agree with their section. Sampled distances are diagnostics, not
continuous swept-volume certification.

The production ellipse at TCP `p` uses path tangent `t`, robot normal `n`, width
`w` and height `h`:

```text
a = normalize(n - t(t dot n)),  b = normalize(n cross t)
E(theta) = p - (h/2)a + (w/2)sin(theta)b + (h/2)cos(theta)a
```

It lies below the TCP along projected profile axis `a`, which need not equal
robot axis `n`. A wall's maximum ellipse support depends on both width and height
projections; a correct chart half-width inset alone does not guarantee its crest
matches the world wall. Even ideal equal-height ellipses fitting a flat wall can
recess by `w/2` at touching layer interfaces. That idealized scallop illustrates
the distinction; it is not a measured allowance or automatic pass for this model.

Every final TCP receives an independent first-positive previous-section triangle
ray using its final normal. Report hits/misses, min/max, weighted RMS and P95
absolute deviation about authored 8 mm, maximum deviation, exact 6–12 mm violations
and violations outside the separate +/-0.05 mm allowance. Weights are half the
incident final edge lengths. Best-fit mean-height statistics remain separate from
the authored target. Stored heights must agree with the independent oracle.

Robot-chord diagnostics sample straight final TCP segments at a stated maximum
interval with normalized linear interpolation of endpoint axes. They are sampled
checks of that motion assumption, not continuous guarantees or chart-remapped
curves. Target and chord results are kept separate.

Completeness covers all components, tags, junctions, outer budgets and prescribed
ribs outside intentional slots. Cap/wall drift, nonjunction turning and tiny
edges are separate quality metrics. Counts and metrics describe the same
candidate. Pipeline wall time excludes input and diagnostic serialization, both
reported separately, and includes correction/rebuilds. Worker sums are not wall
time. Fabrication failure retains complete inspection geometry but clears the
combined export result; no clamped heights or silent method fallback are allowed.

## Measured results

### Primary result: final pipe-envelope near-match is not established

The audit evaluates the **actual native 16-sided elliptical loft**, including
its quads/caps triangulated for ray tests. It casts inward from outside the
whole bead bounding box at 5,000 deterministic area-weighted source-side-wall
samples. The first bead hit measures the visible surface of the bead union,
without mistaking every buried bracing face for an exterior error. Positive
signed offset is outward overshoot; negative is inward recession. Source caps
are excluded because hollow/infill and the unprinted substrate are not exterior
side-wall failures. This is not full-part or continuous Hausdorff certification.

To separate surface scalloping from crest placement, a second metric takes the
maximum signed support of each native profile ring against its nearest
matching-tag source triangle plane. Its 8,967 tag/ring samples are weighted by
path arc. This is a local-plane crest metric, not an exact solid signed distance.
A third check casts 288 corner-bisector rays. Intentional seam/slot openings are
included and reported; they are never silently masked as successes.

| Final native pipe metric, mm unless noted | Baseline | Joint | Block |
| --- | ---: | ---: | ---: |
| Ring-crest RMS | 1.107770 | 1.107617 | 1.107825 |
| Ring-crest signed min / max | -7.864937 / +3.139876 | -7.864039 / +3.140586 | -7.865012 / +3.140312 |
| Visible wall median signed offset | -2.417939 | -2.428776 | -2.418529 |
| Visible wall signed P05 | -11.319632 | -11.346158 | -11.316521 |
| Visible wall RMS | 6.725776 | 6.707633 | 6.717653 |
| Visible hits / misses, of 5,000 | 4,983 / 17 | 4,982 / 18 | 4,983 / 17 |
| Maximum visible outward overshoot | 2.200924 | 2.200747 | 2.201565 |
| Maximum visible inward ray recession | 97.096083 | 97.100793 | 97.095904 |
| Corner-bisector inward recession range | 4.118653–19.512860 | 4.137081–19.265491 | 4.127480–19.507331 |

The large inward tails include rays through openings that hit a distant bead,
rather than a 97 mm displacement of a nearby pipe wall. They remain relevant
coverage diagnostics and are not excluded from the table. Ordinary elliptical
scallops also contribute to wall recession. Neither explanation grants automatic
acceptance: the user's near-match tolerance is unspecified, and both crest errors
and the visible/coverage tails are reported in raw millimetres.

| Same source probes paired to baseline | Joint | Block |
| --- | ---: | ---: |
| Absolute envelope change P95, mm | 0.109611 | 0.008292 |
| Largest absolute envelope change, mm | 24.722698 | 17.144469 |
| Maximum increase in absolute source error, mm | 22.312806 | 0.065412 |
| Changed hit/miss status | 1 | 0 |

Most probes change little, but the worst local changes and one changed coverage
status prevent a claim that the complete pipe shape is unchanged. At probe 133
on FaceTag 3, position `(348.9012,534.0243,199.6034)` mm, inward offset worsens
from 14.89286 to 37.20567 mm. The first hit switches from an outer layer-17
bead near its top/neck ridge to an internal tag-0 bead on the same saved layer.
The ray is grazing (normal cosine 0.0941); the cause of the lost outer coverage
is not fully diagnosed and the tail remains a genuine measured result. It is
not attributed to a seam. Conversely, probe 693's largest absolute change is an
improvement, from -39.79375 to -15.07106 mm; it is distinct from the worst
worsening above.
The native profile-top/TCP discrepancy is exactly zero. A 24-ray independent
brute-force oracle per method agrees with the accelerated ray audit to at most
0.000000000000185 mm, with no hit-status mismatch. This checks the sampled ray
calculation, not all possible points on the surface. Envelope diagnostics take
14.78/15.45/15.61 s for baseline/joint/block, outside timed slicing pipelines.

![Measured native pipe-envelope offsets: visible wall surface and local ring crests](images/bidirectional-pipe-envelope.png)

The plotted wall panel clips its horizontal range for readability and labels
out-of-range hits and misses explicitly; the complete numeric tails are above.
A similar histogram or a realistic pipe rendering is not evidence of a shape
pass. The prototype has no hard final-bead-envelope constraint, and these sampled
results do not certify the user's primary requirement.


### Known-solution controls: coupling removes long-wave error

The generated `same-objective-ablation.json` compares the same uniformity/band
objective, material guides, source guards and control basis. The full temporal
control cases below use one internal temporal control per intermediate layer,
two by two spatial controls and 20 threads. Both methods receive at most 12
iterations and the same 5-second soft correction budget. They start inside the
broad physical band but with deliberately uneven heights; reaching the band is
therefore not sufficient to pass the uniformity test.

| Stack intervals | Method | Initial RMS about 8 mm | Final RMS | Maximum deviation | Accepted iterations | Wall time |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 64 | Joint temporal coupling | 1.125345 mm | 0.00000426 mm | 0.0000305 mm | 1 | 61.35 ms |
| 64 | Matched temporal-block ablation | 1.125345 mm | 1.105980 mm | 1.562927 mm | 12 | 648.59 ms |
| 128 | Joint temporal coupling | 1.126034 mm | 0.0000105 mm | 0.0000610 mm | 1 | 153.53 ms |
| 128 | Matched temporal-block ablation | 1.126034 mm | 1.118202 mm | 1.573804 mm | 12 | 1,278.67 ms |

These are single-run measured analytic controls, not actual-model timing or a
general speedup claim. The joint method recovers the representable planar
solution, whereas the block ablation leaves most of the long-wave error under
the same limits. With nine temporal controls, joint also converges in one update;
the 64-interval block case remains imperfect after 12 updates, while the
128-interval block case stops after eight updates at an unsupported contact.
Only the full-temporal cases above support the reported matched rate comparison.
The test suite also exercises
moving-current-normal/previous-triangle finite differences, nearest positive hit
selection, unsupported rays, curved offsets and incompatible fixed caps;
all 32 final native checks pass.

![Measured analytic coupling controls, not actual-part runtime](images/bidirectional-coupling-control.png)

### Actual geometry: final runs do not meet the height bounds

All final measurements below come from `actual-{baseline,joint,lagged}-final`
records and the independent run-0 audits. They use the same complete-component
Harmonic seed, 61 TCP layers, 20 threads and authored 8 mm target. Joint and block
ablation share the 576-unknown basis, objective, guards, 32-iteration limit and
10-second soft correction deadline. The uncorrected baseline is not a
same-objective optimization competitor. All 32 native checks pass (29.62 s).

| Independent final TCP metric | Baseline | Joint stack | Temporal-block ablation |
| --- | ---: | ---: | ---: |
| Targets / ray hits | 16,502 / 16,502 | 16,505 / 16,505 | 16,495 / 16,495 |
| Misses | 0 | 0 | 0 |
| Minimum height, mm | 5.094367 | 5.095378 | 5.094475 |
| Maximum height, mm | 18.808290 | 18.806113 | 18.806803 |
| Weighted RMS about 8 mm | 1.965476 | 1.965137 | 1.965445 |
| Weighted absolute-deviation P95, mm | 3.006694 | 3.006190 | 3.006776 |
| Maximum absolute deviation, mm | 10.808290 | 10.806113 | 10.806803 |
| Outside exact 6–12 mm | 211 | 211 | 211 |
| Outside band with 0.05 mm allowance | 195 | 195 | 195 |
| Stored-height/oracle maximum error, mm | 0.000000945 | 0.000000941 | 0.000000649 |

![Measured final TCP distributions by layer; the actual discrepancy is almost unchanged](images/bidirectional-height-distribution.png)

The joint final-target RMS improvement is **0.000339 mm (0.0173%)**: negligible
practical change. Its fixed material-guide RMS is separately 1.965476 to
1.965038 mm; it is not substituted for the regenerated final-target result.
The final target counts differ only in independent inner sampling. All methods
retain 62 complete sections, 62 path components, 244 outer junctions (four per
layer), all side tags and identical section connectivity. Fixed caps have zero
measured drift. Endpoint-inclusive outer budgets are `{3:53,4:20,5:53,6:21}` on
every layer. All 183 prescribed ribs pass all 3,702 centerline probes outside the
authored trim gaps. This is sampled coverage evidence, not a bead-solid proof.

Outer nonjunction turning P99 is 7.678900 degrees baseline, 7.680583 joint and
7.678884 block; maximum is 68.620489 degrees for all. The baseline best-fit mean
height is 9.541754 mm, with RMS variation 1.219053 mm about that mean; this does
not replace the authored 8 mm objective.

| Independent straight-chord check, at most 1 mm sample spacing | Baseline | Joint | Block |
| --- | ---: | ---: | ---: |
| Samples / hits | 214,872 / 214,872 | 214,872 / 214,872 | 214,881 / 214,881 |
| Minimum / maximum, mm | 5.094615 / 18.432577 | 5.095624 / 18.430439 | 5.094710 / 18.431117 |
| Weighted RMS about 8 mm | 1.947162 | 1.946855 | 1.947142 |
| Outside exact band | 2,259 | 2,254 | 2,256 |
| Outside band with 0.05 mm allowance | 2,086 | 2,086 | 2,086 |

These sampled chord statistics use normalized linear endpoint-axis interpolation;
they exclude TCP endpoints checked separately above. No continuous motion or
printed-footprint guarantee follows from all samples hitting.

| Sequential pipeline wall time, seconds | Run 0 | Run 1 | Run 2 | Median |
| --- | ---: | ---: | ---: | ---: |
| Baseline | 4.539 | 4.522 | 4.733 | 4.539 |
| Joint | 15.852 | 14.594 | 15.316 | 15.316 |
| Block | 14.134 | 14.095 | 13.687 | 14.095 |

![Final target histogram and measured pipeline median/range, diagnostic costs excluded](images/bidirectional-height-and-runtime.png)

Joint correction alone takes 6.123/5.890/6.289 s; block correction
4.987/4.790/4.828 s. Each accepts 3 updates in 4 iterations, with 4 numerical
factorizations and 33 line-search trials. Neither exhausts the 10-second limit.
Maximum accepted displacement is 0.078148 mm joint and 0.054727 mm block.
Run-0 joint timing contains 0.205 s contact linearization, 0.864 s reduced-system
assembly/solve, 4.180 s trial geometry validation, 1.543 s geometry/chart
publication after correction and 3.418 s final-path regeneration. These are
inclusive profiler categories, not independent values to sum indiscriminately.

Input loading costs 0.068/0.120/0.186 s for baseline/joint/block, separately from
pipeline time. Full independent target-plus-chord audits cost 18.35/19.28/18.31 s,
also excluded from solver comparisons. Root exports and later envelope analysis
are diagnostic costs, not hidden solver work.

After three accepted joint updates, the next line-search direction cannot pass
`Self-intersecting complete layer.` The block case similarly stops at
`Transported material triangle folded.` These are rejected trial states; the
retained candidate is the last validated complete state. Maximum retained wall
error is 0.0000415 mm joint and 0.0000400 mm block. Both experimental adapters
return fabrication failure and clear the combined export result because 195
final TCPs still violate the tolerated bounds; geometry and per-layer paths stay
available for inspection. Heights are never clamped.

![Actual Alice2 complete-component Harmonic baseline](images/bidirectional-baseline-alice2.png)

This actual baseline framebuffer shows paths and ownership fields. The candidate
production pipe mesh is shown below, with faces and wireframe. It was captured
from the real Alice2 renderer, not from Rhino or a mockup. The native diagnostic
builder uses the production 16-sided TCP-top ellipse loft: the joint output has
264,080 vertices and 263,212 faces; its 301.757 ms mesh build is outside the timed
slicing pipeline. The screenshot shows layered shape but does not measure or
certify conformity to the input envelope.

![Actual Alice2 joint candidate: production elliptical pipe mesh](images/bidirectional-joint-pipes-alice2.png)

The additional verified candidate path/field capture is
[bidirectional-joint-alice2.png](images/bidirectional-joint-alice2.png). The
independent swept-bead envelope audit is reported first above; height results
and visual similarity alone do not establish the primary shape requirement.

### What this result establishes and what remains unresolved

The planar controls support the specific computational claim that global
cap-coupled updates remove a representable low-frequency spacing error more
effectively than dropping the temporal coupling. The actual model does **not**
demonstrate a useful height improvement, fabrication feasibility or runtime
advantage. The existing band violations remain, and final pipe-envelope
near-match is not established, which is the primary acceptance requirement.

An earlier diagnostic run exposed a concrete obstruction: section 5 triangle 602 is
`[415,414,42]`, with boundary edge `414–415`. Vertex 415 lies at the source quad
68 triangulation seam, and 414 at the quad 68/69 seam. The two facets of the
nonplanar quad differ by about 4 degrees. Independent vertex retraction can put
the endpoints on different facets while the unchanged connecting chord leaves
the faceted solid. The complete-face guard correctly rejects that trial.

The final implementation repairs this specific problem with connected planar
source-patch and crease identity; it retains the complete-face guard. Progress
increases to three accepted updates but then meets the different self-intersection
guard described above. Neither rejected direction proves the 6–12 mm problem
infeasible. Loosening guards to claim success is not justified.

**Future research, not completed work:** make the outer offset bead-aware in
world coordinates, using actual profile height, width, tangent and normal in its
wall-support equation. Keep authored widths fixed initially; couple admissible
TCP inset and corner joins to a measured crest/envelope tolerance, with slots
and caps assessed explicitly. This must precede height gains that alter the
outer pipe surface. Compatible remeshing/adaptive controls can then address
folding directions, followed by ideal two-ended initialization. Scallop amplitude
and full coverage require separate design choices; a crest match alone is not a
full visible-surface match.

## Reproduce and inspect

The experiment sources are:

| Responsibility | Source |
| --- | --- |
| Public solver contract and defaults | Toolsets `include/zspace/zToolsets/fabrication/slicing/utils/BidirectionalLayerOptimizer.h` |
| Shared controls, ray/Jacobian, trial validation and reduced solve | Toolsets `src/zToolsets/fabrication/slicing/zSlicer/bidirectional/BidirectionalLayerOptimizer.cpp` |
| Analytic and derivative controls | Toolsets `tests/smoke/zspace_toolsets_bidirectional.cpp` |
| Harmonic-derived experiment adapter and final-path guard | Alice2 `alice2/include/zspace/zBidirectionalExperiment.h` |
| Actual-model runner and geometry/metadata export | Alice2 `alice2/verification/bidirectional_review.cpp` |
| Independent previous-section ray oracle | Alice2 `alice2/verification/bidirectional_ray_review.h` |
| Opt-in actual viewer hook | Alice2 `alice2/include/zspace/zSlicerViewValidation.h` and `alice2/userSrc/zspace/sketch_harmonic_slicer_test.cpp` |

The build uses Visual Studio 2022 Release, native OpenUSD 26.08 and the existing
TetGen library. From the Alice2 repository root, these commands reproduce the
build and sequential actual-model measurements with matching source changes:

```powershell
$repo = 'C:/Users/Wo.Lin/source/repos/zspace_alice2'
$toolsets = 'C:/Users/Wo.Lin/source/repos/zspace_toolsets/build/worktrees/task-008-print-path-post-processing'
$build = "$repo/alice2/build_bidirectional"
$usdSdk = "$repo/alice2/sdk/openusd/openusd-native-26.08-windows-x64-357d5957a28a"
$tetgen = "$repo/alice2/build_zspace_v3/tetgen-native/Release/tetgen.lib"
$py = 'C:/Users/Wo.Lin/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe'
& "$repo/alice2/build_with_zspace.bat" -Jobs 4 -Test `
  -BuildDir $build -ToolsetsDir $toolsets `
  -OpenUSDRoot $usdSdk -TetgenLibrary $tetgen
& "$repo/alice2/verification/run_bidirectional_review.ps1" `
  -BuildDirectory $build -Python $py -Runs 3 `
  -CorrectionMilliseconds 10000 -Threads 20
```

The stable driver defaults to the exact shared input path/hash recorded above,
runs baseline/joint/lagged serially, then performs the independent target/chord
checks. Raw geometry, logs and audits are in `alice2/build_bidirectional/review`;
compact measurements and source identities are under this document's `data/`.
`baseline` retains all complete components on the Harmonic schedule with the
legacy surface optimizer disabled. `lagged` is the new temporal-block ablation,
not the legacy optimizer. Native baseline `success=true` means stage completion;
it does not establish height compliance. Final domain tables use independent
metrics. Experimental failure clears combined fabrication output and allows
retained candidate inspection.

The offline production mesh runner accepts:

```text
alice2_bidirectional_printmesh_review.exe saved-paths.json original-input.usda printmesh.json
```

For the candidate, use `actual-joint-final-run0.json` and the unchanged shared
USD; output is `actual-joint-final-printmesh.json`. This diagnostic mesh and
subsequent envelope auditing are outside measured pipeline times. The
machine-readable ring/site identities permit association with the original
layer, component and target.

The existing method buttons remain unchanged. To inspect the experiment in the
real Alice2 viewer, set these opt-in variables and run the separate runtime:

```powershell
$env:ALICE2_VALIDATE_SLICER_INPUT = '\\zaha-hadid.com\Data\Projects\4163_Carbcomn\4163_Codex\shared-assets\slicer_inputs\example_facetags_3-6.usda'
$env:ALICE2_VALIDATE_BIDIRECTIONAL = '1'
$env:ALICE2_VALIDATE_ALLOW_PARTIAL = '1'
$env:ALICE2_VALIDATE_DISPLAY_MODE = '6'
& ./alice2/run_with_zspace.bat build_bidirectional
```

Display 6 is the production ellipse-loft pipe view; display 5 shows paths and
fields. Partial mode is inspection only and does not enable fabrication export.
Use the saved F1 camera and `k`/`K` to cycle views. Start a clean environment to
return to normal interactive loading. Preserve `build_surface_height` and its
matching DLLs as the production baseline.

All figures here are actual framebuffer captures or standard Matplotlib plots
from saved measured geometry/results. The PDF source is this Markdown with the
same figures. Source/packaged JS-WASM runtimes are
not rebuilt or replaced by this experiment; no commit/push or cloud publication
is part of this test.
