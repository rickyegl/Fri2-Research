"""Run from the repo root with PYTHONPATH=. and Matplotlib to redraw the profile plot."""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from train.plates.shapes import PROFILES, model, scenario
from train.plates.depth import scan,cloud,fit

fig,axes = plt.subplots(4,2,figsize=(12,10),sharex=True,sharey=True)
fig.subplots_adjust(left=.075,right=.98,bottom=.09,top=.84,hspace=.42,wspace=.1)
ink = '#172F49'
fig.text(.075,.945,'What the stereo pair sees at the rim',fontsize=23,color=ink,weight='bold')
fig.text(.075,.91,'Synthetic depth  •  80 cm above the table  •  One matched scene per profile  •  Seed 981209, scene 0',fontsize=12,color=ink)
for p,ax in zip(PROFILES,axes.flat):
    items,j = scenario(p,981209,0)
    m = model(items,j,p)
    if p.name=='proxy':
        x,y = [60,6,6,0],[6,6,21,21]
    else:
        x,y = [60]+[s[0] for s in p.sections],[p.sections[0][1]]+[s[1] for s in p.sections]
    ax.plot(x,y,c=ink,lw=2.5,label='Model surface')
    for mode,color,marker in [('720p','#CB5513','s'),('1080p','#007F80','o')]:
        xyz = cloud(scan(m,j,mode),mode,981209,0)
        a = fit(xyz)
        inward = 1000*(a.diameter/2-np.linalg.norm(xyz[:,:2]-a.xy,axis=1))
        mid = np.arange(59,0,-2)
        vals = [np.median(1000*xyz[abs(inward-x)<1,2]) for x in mid]
        ax.plot(mid,vals,color=color,marker=marker,ms=3.2,lw=1,label=mode+' median')
    ax.set_title(p.name.replace('_',' ').title()+'   /   '+str(p.diameter)+' mm',loc='left',fontsize=12,color=ink,weight='bold')
    ax.grid(axis='y',alpha=.2)
    ax.set(xlim=(60,-2),ylim=(-2,49),yticks=[0,10,20,30,40])
    ax.spines[['top','right','left']].set_visible(False)
    ax.tick_params(colors=ink,length=0,pad=6)
    ax.spines['bottom'].set_color('#adbac4')
fig.legend(*axes.flat[0].get_legend_handles_labels(),loc='upper left',bbox_to_anchor=(.063,.905),ncol=3,frameon=False)
fig.text(.014,.45,'Height above table (mm)',rotation=90,va='center',fontsize=12,color=ink)
fig.text(.53,.03,'Distance inward from rim (mm)    •    Each estimate uses its own fitted edge',ha='center',fontsize=12,color=ink)
fig.savefig(Path(__file__).with_name('profiles.png'),dpi=125)
