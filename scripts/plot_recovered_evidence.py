#!/usr/bin/env python3
"""Render static scientific figures from validated derived evidence."""
import argparse
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation import public_recovered_evidence as public


def render(data,directory):
    public.validate(data)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    directory=Path(directory);rows=data['records'];colors={'native':'#2563eb','python':'#0d9488'}
    fig,axes=plt.subplots(1,2,figsize=(12,5.4));fig.subplots_adjust(left=.07,right=.98,bottom=.22,top=.82,wspace=.28)
    for offset,backend in zip((-.19,.19),public.BACKENDS):
        numbers=[sum(r['passed'] for r in rows if r['backend']==backend and r['scenario']==name) for name in public.SCENARIOS]
        axes[0].bar(np.arange(3)+offset,numbers,width=.34,color=colors[backend],label=backend.title())
        for x,n in zip(np.arange(3)+offset,numbers):axes[0].text(x,n+.15,f'{n}/10',ha='center',fontsize=10)
        for index,name in enumerate(public.SCENARIOS):
            selected=[r for r in rows if r['backend']==backend and r['scenario']==name and public.finite(r['metrics']['place_error_m'])]
            for shift,row in zip(np.linspace(-.07,.07,len(selected)),selected):
                axes[1].scatter(index+offset+shift,row['metrics']['place_error_m']*1000,
                    marker='o' if row['passed'] else 'x',s=27,color=colors[backend],alpha=.8)
    for ax in axes:
        ax.set_xticks(range(3),('Negative Y','Center Y','Positive Y'))
        ax.spines[['top','right']].set_visible(False);ax.grid(axis='y',color='#e5e7eb',linewidth=.7);ax.set_axisbelow(True)
    axes[0].set_ylim(0,11.5);axes[0].set_ylabel('Successful slots / 10 planned');axes[0].set_title('Task outcomes: every planned slot retained')
    axes[1].set_ylabel('Observed placement error (mm)');axes[1].set_title('Finite placement measurements; missing is not zero')
    handles,labels=axes[0].get_legend_handles_labels();fig.legend(handles,labels,loc='upper center',bbox_to_anchor=(.5,.92),ncol=2,frameon=False)
    summary=data['summary'];fig.suptitle(f"Recovered simulation cohort: {summary['successes']}/{summary['planned_slots']} full tasks",fontsize=15)
    fig.text(.07,.12,'60 fixed slots | 61 attempts | 1 retained user interruption | original failure retained',fontsize=10)
    fig.text(.07,.075,'One failed slot has no placement measurement; it remains in task rates, not plotted as zero.',fontsize=9)
    fig.text(.07,.035,'Frozen RGB-D replay; mixed execution commits; retrospective recovery. No old formal gate or causal framework ranking.',fontsize=8)
    fig.savefig(directory/'overview.png',dpi=160,metadata={'Software':'panda recovered cohort evidence'})
    fig.savefig(directory/'overview.svg',metadata={'Date':None});plt.close(fig)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--directory',type=Path,required=True)
    args=parser.parse_args(argv);render(json.loads((args.directory/'evidence.json').read_text()),args.directory)


if __name__=='__main__':main()
