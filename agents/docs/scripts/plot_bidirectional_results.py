"""Recreate scientific figures from saved actual-geometry experiment data."""
from pathlib import Path
import argparse
import json
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'alice2/build_bidirectional/python-deps'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def heights(data):
    return [np.concatenate([np.asarray(p['heights'], float) for p in layer]) for layer in data['paths3D']]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('baseline', type=Path)
    parser.add_argument('prototype', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    base, joint = [json.loads(p.read_text(encoding='utf-8-sig')) for p in (args.baseline, args.prototype)]
    args.output.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False, 'savefig.facecolor': 'white'})
    fig, axes = plt.subplots(2, 1, figsize=(10, 6.8), sharex=True, constrained_layout=True)
    for ax, data, name, color in zip(axes, (base, joint), ('Harmonic baseline', 'Joint stack prototype'), ('#245b91', '#a74532')):
        h = heights(data); x = np.arange(1, len(h)+1)
        ax.axhspan(6, 12, color='#c4dfc0', alpha=.5, label='Requested 6-12 mm')
        ax.axhline(8, color='#23303d', linewidth=1, linestyle='--', label='Nominal 8 mm')
        ax.fill_between(x, [v.min() for v in h], [v.max() for v in h], color=color, alpha=.22, label='Target minimum to maximum')
        ax.plot(x, [np.median(v) for v in h], color=color, linewidth=1.8, label='Target median')
        ax.set(ylabel='Actual TCP gap (mm)', title=name, ylim=(0, max(14, max(v.max() for v in h)*1.08)))
        ax.grid(alpha=.15); ax.legend(fontsize=8, loc='upper left', ncol=2)
    axes[-1].set_xlabel('Printed layer (substrate excluded)')
    fig.suptitle('Actual geometry - regenerated TCP gap distribution', fontsize=14)
    fig.savefig(args.output/'bidirectional-height-distribution.png', dpi=180); plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2), constrained_layout=True)
    all_values = [np.concatenate(heights(d)) for d in (base, joint)]
    bins = np.linspace(min(v.min() for v in all_values), max(v.max() for v in all_values), 70)
    for values, label, color in zip(all_values, ('Harmonic baseline', 'Joint stack prototype'), ('#245b91', '#a74532')):
        axes[0].hist(values, bins=bins, histtype='step', density=True, linewidth=1.6, label=label, color=color)
    axes[0].axvspan(6,12,color='#c4dfc0',alpha=.3); axes[0].axvline(8,color='#23303d',linestyle='--',linewidth=1)
    axes[0].set(xlabel='Actual TCP gap (mm)',ylabel='Target density',title='All final TCP targets'); axes[0].legend(fontsize=8)
    for data, source, label, color in zip((base,joint),(args.baseline,args.prototype),('Baseline','Prototype'),('#245b91','#a74532')):
        repeated=source.with_name(source.name.replace('-run0.json','-runs.json'))
        values=np.asarray([r['pipelineMs']/1000 for r in json.loads(repeated.read_text())['runs']]) if repeated.exists() else np.asarray([data['pipelineMs']/1000])
        position=0 if label=='Baseline' else 1
        middle=np.median(values)
        axes[1].bar(position,middle,color=color,width=.6,yerr=np.array([[middle-values.min()],[values.max()-middle]]),capsize=5)
        axes[1].text(position,values.max()+.35,f'{middle:.2f} s',ha='center',fontsize=9)
    axes[1].set(xticks=[0,1],xticklabels=['Baseline','Prototype'],ylabel='Production pipeline time (s)',title='Median and range; diagnostics excluded')
    axes[1].margins(y=.15)
    for ax in axes: ax.grid(axis='y',alpha=.15)
    fig.savefig(args.output/'bidirectional-height-and-runtime.png',dpi=180);plt.close(fig)
    ablation=args.prototype.parent/'same-objective-ablation.json'
    if ablation.exists():
        runs=[r for r in json.loads(ablation.read_text())['runs'] if not r['coarse']]
        fig, axes=plt.subplots(1,2,figsize=(10,4.2),constrained_layout=True)
        positions=np.arange(2)
        for jointflag,label,color,offset in [(False,'Temporal-block approximation','#a74532',-.17),(True,'Joint solve','#245b91',.17)]:
            selected=[next(r for r in runs if r['intervals']==n and r['joint']==jointflag) for n in (64,128)]
            axes[0].bar(positions+offset,[r['afterRms'] for r in selected],width=.32,label=label,color=color)
            axes[1].bar(positions+offset,[r['milliseconds']/1000 for r in selected],width=.32,label=label,color=color)
            for x,r in zip(positions+offset,selected):
                axes[0].text(x,r['afterRms']*1.4,str(r['iterations'])+(' iteration' if r['iterations']==1 else ' iterations'),ha='center',fontsize=8)
        axes[0].set(yscale='log',ylabel='Final RMS error from 8 mm (mm)',title='Same uniformity objective and controls')
        axes[1].set(ylabel='Measured solver time (s)',title='Synthetic controls; not actual-part runtime')
        for ax in axes:ax.set(xticks=positions,xticklabels=['64 intervals','128 intervals']);ax.grid(axis='y',alpha=.15)
        axes[1].legend(fontsize=8)
        fig.savefig(args.output/'bidirectional-coupling-control.png',dpi=180);plt.close(fig)
    probe_files=[p.with_name(p.name.replace('-run0.json','-envelope.probes.npz')) for p in (args.baseline,args.prototype)]
    if all(p.exists() for p in probe_files):
        fig,axes=plt.subplots(1,2,figsize=(10,4.5),constrained_layout=True)
        for path,label,color,style in zip(probe_files,('Baseline','Joint prototype'),('#245b91','#a74532'),('-','--')):
            with np.load(path) as probes:
                visible=probes['visible'];finite=visible&np.isfinite(probes['offsets'])
                values=probes['offsets'][finite]
                axes[0].hist(values,bins=np.linspace(-25,5,61),weights=probes['weights'][finite]/probes['weights'][visible].sum(),histtype='step',linewidth=1.8,color=color,linestyle=style,label=label)
                ring=probes['ringOffsets'];weights=probes['ringWeights']
                axes[1].hist(ring,bins=np.linspace(-9,4,66),weights=weights/weights.sum(),histtype='step',linewidth=1.8,color=color,linestyle=style,label=label)
                distant=int(np.sum((values < -25)|(values > 5)));missing=int(np.sum(visible&~np.isfinite(probes['offsets'])))
                y=.94 if label=='Baseline' else .86
                axes[0].text(.03,y,f'{label}: {distant} hits outside plot; {missing} misses',transform=axes[0].transAxes,fontsize=8,color=color)
        axes[0].set(title='Visible pipe surface along block wall normals',xlabel='Signed offset from block (mm)',ylabel='Area fraction per 0.5 mm bin',xlim=(-25,5))
        axes[1].set(title='Native ellipse crests against local wall planes',xlabel='Signed crest offset (mm)',ylabel='Arc-weighted fraction per 0.2 mm bin',xlim=(-9,4))
        for ax in axes:
            ax.axvline(0,color='#23303d',linestyle=':',linewidth=1)
            ax.grid(axis='y',alpha=.15)
        axes[1].legend(fontsize=8)
        fig.suptitle('Actual print geometry: negative = inward; positive = outward',fontsize=13)
        fig.savefig(args.output/'bidirectional-pipe-envelope.png',dpi=180);plt.close(fig)
    print('Saved measured figures to', args.output)


if __name__ == '__main__':
    main()
