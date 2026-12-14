"""Illustrated task report from verified paired-bracing exports."""
from pathlib import Path
import json, shutil
from datetime import datetime,timezone
from PIL import Image, ImageDraw, ImageFont
from reportlab.platypus import SimpleDocTemplate,Paragraph,Spacer,Image as PDFImage,PageBreak
from reportlab.lib.styles import getSampleStyleSheet
from reportlab.lib.units import mm

root=Path(r'\\zaha-hadid.com\Data\Projects\4163_Carbcomn\4163_Codex')
h=root/'history/20261103-top-bottom-bracing-6941fc74-Lin'
b=Path('build_seam_side');p=b/'review'
stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
out=root/'docs'/('paired-bracing-'+stamp);(out/'images').mkdir(parents=True)
def read(name):return json.loads((p/name).read_text())
d=read('bracing-final-harmonic-run0.json');a=read('bracing-final-harmonic-blend.json');paired=d['pairedBracing']
plot=Image.new('RGB',(1500,650),'white');draw=ImageDraw.Draw(plot);font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',22)
bottom=paired['bottomUV'];top=paired['topUV']
allpts=bottom['positions']+top['positions'];lo=[min(q[j] for q in allpts) for j in range(2)];hi=[max(q[j] for q in allpts) for j in range(2)]
for panel,t in enumerate([0,.5,1]):
    x0=panel*500;draw.text((x0+35,15),f'Weighted UV target: t = {t:g}',font=font,fill='black')
    pts=[[(1-t)*x+t*y for x,y in zip(q,r)] for q,r in zip(bottom['positions'],top['positions'])]
    def xy(q):return (x0+45+(q[0]-lo[0])/(hi[0]-lo[0])*410,590-(q[1]-lo[1])/(hi[1]-lo[1])*510)
    for i,j in zip(bottom['edges'][::2],bottom['edges'][1::2]):draw.line([xy(pts[i]),xy(pts[j])],fill='#006e97',width=3)
plot.save(out/'images/uv-targets.png')
shot=sorted((b/'bin_bracing/Release/src/screenshots').glob('*_F1.png'))[-1]
assert Image.open(shot).size==(3840,2160)
shutil.copy2(shot,out/'images/native-layer30.png')
text=[
 'Project 4163; task subtask-6941fc74-da1c-4f66-a8ae-ca859a684d01. Owner/reviewer: Wo Lin. Review pending. Scope: paired top/bottom bracing, sample USD, native validation and Alice2 desktop. Generated '+stamp+'.',
 'Input: /Slicer_bracing remains the bottom graph; optional /Slicer_bracing_top supplies top curves. Counts and open/closed types must match. Curve order and direction define correspondence. The sampler preserves the union of both curves\u2019 corner parameters, allowing different vertex counts. Both cap graphs use the existing paired bracing width IDs.',
 'Method: map paired samples to their respective cap UV. Blend UV(t) = (1-t) bottomUV + t topUV, with t from normalized volumetric iso-values, not world Z or layer index. Realize on each layer chart. For out-of-domain UV targets, use the true closest valid UV point and expose the correction count and magnitude in the desktop inspector.',
 f'Validation: 34/34 native tests pass. Independent check covers {a["layers"]} section graphs and three braces per cap. Maximum cap-curve distance is {max(a["capCurveResidualMm"]):.7f} mm. Maximum closest-UV placement residual is {a["maximumClosestUVResidual"]:.8f}; connectivity is preserved. Bottom-only source, sections, charts, bracing and final paths are exactly unchanged from the retained baseline.',
 f'Approximation remains explicit: {a["outsideDomainTargets"]} sampled targets lie outside their layer UV domain. Maximum difference from the ideal weighted target is {a["maximumUVResidual"]:.8f} UV units. Exact interpolation at every intermediate sample is therefore not claimed. This is reported as a domain conflict, not hidden by changing the input or dropping braces.',
 'Sample: example_facetags_3-6.usda now contains three top curves on the unchanged top cap. They are derived from the prior top brace layout with a 15 mm unfolded-chart offset to demonstrate blending. The original is retained as example_facetags_3-6-bottom-only.usda. This authoring operation is separate from the generic solver.',
 'Native screenshot: Harmonic, displayed layer 30, saved F1, native 3840x2160 with 1x UI. UV-target diagrams show prescribed interpolation, not proof that every target lies inside a layer domain. Topology mode explicitly rejects paired bracing; Harmonic-derived modes support it. Existing wave, gap-band and Full Map UVW orientation limitations remain outside this feature.',
 'Next: validate the updated USD and the desktop diagnostic, then test other paired geometries. No completion or fabrication qualification is claimed before review. Detailed data, failed initial audit, source snapshots and task receipts are retained in the linked history.'
]
md='# Weighted UV top/bottom bracing\n\n'+'\n\n'.join(text)+'\n\n![UV targets](images/uv-targets.png)\n\n![Native layer 30](images/native-layer30.png)\n\nHistory: '+str(h/'summary.md')+'\n'
(out/'report.md').write_text(md,encoding='utf8')
styles=getSampleStyleSheet();story=[Paragraph('Weighted UV top/bottom bracing',styles['Title'])]
for q in text[:4]:story.extend([Paragraph(q,styles['BodyText']),Spacer(1,3*mm)])
story.extend([PDFImage(str(out/'images/uv-targets.png'),width=178*mm,height=77.1*mm),PageBreak(),Paragraph('Native validation and limitations',styles['Heading1'])])
for q in text[4:6]:story.extend([Paragraph(q,styles['BodyText']),Spacer(1,3*mm)])
story.extend([PDFImage(str(out/'images/native-layer30.png'),width=178*mm,height=100.125*mm),Spacer(1,3*mm)])
for q in text[6:]:story.extend([Paragraph(q,styles['BodyText']),Spacer(1,3*mm)])
SimpleDocTemplate(str(out/'report.pdf'),pagesize=(210*mm,297*mm),leftMargin=16*mm,rightMargin=16*mm,topMargin=14*mm,bottomMargin=14*mm).build(story)
(b/'bracing-publication.json').write_text(json.dumps(dict(history=str(h),report=str(out)),indent=2))
print(out)
