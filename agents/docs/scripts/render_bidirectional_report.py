"""Render the repository experiment Markdown to a visually verifiable PDF."""
from pathlib import Path
import argparse
import html
import re
import textwrap
import sys

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'alice2/build_bidirectional/python-deps'))
from reportlab.pdfgen import canvas
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Image, Table, TableStyle, Preformatted, KeepTogether
from reportlab.lib import colors
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib.enums import TA_LEFT
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.utils import ImageReader
import matplotlib


def main():
    parser=argparse.ArgumentParser();parser.add_argument('markdown',type=Path);parser.add_argument('output',type=Path);args=parser.parse_args()
    fontroot=Path(matplotlib.get_data_path())/'fonts/ttf'
    for name,file in [('Report','DejaVuSans.ttf'),('ReportBold','DejaVuSans-Bold.ttf'),('ReportMono','DejaVuSansMono.ttf')]:
        pdfmetrics.registerFont(TTFont(name,str(fontroot/file)))
    pdfmetrics.registerFontFamily('Report',normal='Report',bold='ReportBold',italic='Report',boldItalic='ReportBold')
    styles=getSampleStyleSheet()
    styles.add(ParagraphStyle(name='BodyReport',fontName='Report',fontSize=8.5,leading=12,spaceAfter=7,textColor=colors.HexColor('#172633')))
    styles.add(ParagraphStyle(name='TitleReport',fontName='ReportBold',fontSize=21,leading=26,spaceAfter=16,textColor=colors.HexColor('#173c58')))
    for n,size,lead in [(1,14,19),(2,11,15),(3,9.5,13)]:
        styles.add(ParagraphStyle(name=f'HeadReport{n}',fontName='ReportBold',fontSize=size,leading=lead,spaceBefore=12,spaceAfter=6,keepWithNext=True,textColor=colors.HexColor('#173c58')))
    styles.add(ParagraphStyle(name='CaptionReport',parent=styles['BodyReport'],fontSize=7.5,leading=10,textColor=colors.HexColor('#526474')))
    styles.add(ParagraphStyle(name='BulletReport',parent=styles['BodyReport'],leftIndent=12,bulletIndent=0,spaceAfter=4))
    styles.add(ParagraphStyle(name='CodeReport',fontName='ReportMono',fontSize=7,leading=10,spaceBefore=5,spaceAfter=7))
    width=504
    def inline(s):
        s=html.escape(s.replace('\u2011','-').replace('\u2013','-').replace('\u2014','-'))
        s=re.sub(r'\*\*(.+?)\*\*',r'<b>\1</b>',s)
        s=re.sub(r'`([^`]+)`',r'<font name="ReportMono">\1</font>',s)
        s=re.sub(r'\[([^\]]+)\]\(([^)]+)\)',lambda m:f'<link href="{m[2]}" color="#245b91">{m[1]}</link>',s)
        return s
    story=[];lines=args.markdown.read_text(encoding='utf-8-sig').splitlines();i=0
    while i<len(lines):
        line=lines[i].strip()
        if not line: i+=1;continue
        if line.startswith('```'):
            code=[];i+=1
            while i<len(lines) and not lines[i].strip().startswith('```'):
                code.extend(textwrap.wrap(lines[i],width=100,replace_whitespace=False,drop_whitespace=False) or ['']);i+=1
            block=Preformatted('\n'.join(code),styles['CodeReport'])
            story.append(KeepTogether([block]) if len(code)<=28 else block);i+=1;continue
        image=re.match(r'!\[([^]]*)\]\(([^)]+)\)',line)
        if image:
            imagepath=(args.markdown.parent/image[2]).resolve()
            if not imagepath.exists():raise FileNotFoundError(imagepath)
            iw,ih=ImageReader(str(imagepath)).getSize();height=min(290,width*ih/iw);w=height*iw/ih
            story.append(KeepTogether([Image(str(imagepath),width=w,height=height),Paragraph(inline(image[1]),styles['CaptionReport'])]));i+=1;continue
        if line.startswith('|'):
            table=[]
            while i<len(lines) and lines[i].strip().startswith('|'):
                cells=[x.strip() for x in lines[i].strip().strip('|').split('|')]
                if not all(re.fullmatch(r'[:\- ]+',x) for x in cells):table.append([Paragraph(inline(x),styles['BodyReport']) for x in cells])
                i+=1
            count=max(map(len,table));colwidth=[width/count]*count
            if count==3:colwidth=[110,197,197]
            t=Table(table,colWidths=colwidth,repeatRows=1,hAlign='LEFT')
            t.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),colors.HexColor('#e5edf3')),('LINEBELOW',(0,0),(-1,0),.7,colors.HexColor('#9bb1c1')),('VALIGN',(0,0),(-1,-1),'TOP'),('LEFTPADDING',(0,0),(-1,-1),6),('RIGHTPADDING',(0,0),(-1,-1),6),('TOPPADDING',(0,0),(-1,-1),5),('BOTTOMPADDING',(0,0),(-1,-1),3),('LINEBELOW',(0,1),(-1,-1),.25,colors.HexColor('#d7e0e6'))]))
            story.extend([KeepTogether([t]) if len(table)<=14 else t,Spacer(1,8)]);continue
        heading=re.match(r'^(#{1,4}) (.*)',line)
        if heading:
            level=len(heading[1]);style=styles['TitleReport'] if level==1 else styles[f'HeadReport{min(3,level-1)}']
            story.append(Paragraph(inline(heading[2]),style));i+=1;continue
        bullet=re.match(r'^([-*]|\d+\.) (.*)',line)
        if bullet:
            text=bullet[2];i+=1
            while i<len(lines) and lines[i].startswith('  ') and lines[i].strip() and not re.match(r'^\s*([-*]|\d+\.) ',lines[i]):
                text+=' '+lines[i].strip();i+=1
            story.append(Paragraph(inline(text),styles['BulletReport'],bulletText='\u2022' if bullet[1] in '-*' else bullet[1]));continue
        parts=[]
        while i<len(lines) and lines[i].strip() and not lines[i].lstrip().startswith(('#','```','|','![')):
            if parts and re.match(r'^\s*([-*]|\d+\.) ',lines[i]):break
            parts.append(lines[i].strip());i+=1
        text=' '.join(parts)
        text=re.sub(r'^[-*] ',u'\u2022 ',text)
        story.append(Paragraph(inline(text),styles['BodyReport']))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    def footer(canv,doc):
        canv.setFont('Report',7);canv.setFillColor(colors.HexColor('#647785'));canv.drawString(46,28,'Bidirectional layer experiment | 30 October 2026');canv.drawRightString(550,28,str(doc.page))
    doc=SimpleDocTemplate(str(args.output),pagesize=(596,842),rightMargin=46,leftMargin=46,topMargin=42,bottomMargin=45,title='Bidirectional layer experiment on the actual FaceTag geometry',author='zSpace slicing experiment')
    doc.build(story,onFirstPage=footer,onLaterPages=footer)
    print(args.output)


if __name__=='__main__':main()
