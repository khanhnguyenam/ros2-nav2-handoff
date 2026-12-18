"""Render a GH02 report entirely from portable result tables and the frozen grid."""
import csv, json, zipfile
import numpy as np
from PIL import Image
from .paths import HERE, OUT, RESULTS, FIG, METHODS, CASES, COLORS, MAP, PROFILE, read, digest, save
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

def read_table(name):
    with (OUT/name).open() as f:
        return [{k: v if k in ('condition','method','run','section') else float(v)
                 for k,v in row.items()} for row in csv.DictReader(f)]


def rms(x):
    return np.sqrt(np.mean(x*x))


def render(bundle=False):
    FIG.mkdir(exist_ok=True)
    scores, sections = read_table('scores.csv'), read_table('sections.csv')
    study = read(OUT/'study.json')
    manifests = read(OUT/'manifests.json')
    if digest(MAP)!=study['map_sha256'] or digest(PROFILE)!=study['amcl_sha256']:
        raise ValueError('Map or AMCL profile differs from the recorded study')
    pixels = np.asarray(Image.open(MAP))[::-1]
    grid = np.where(pixels<90,100,np.where(pixels>205,0,-1))
    traces = {(c,m):[] for c in CASES for m in METHODS}
    with (OUT/'traces.csv').open() as stream:
        reader=csv.reader(stream)
        next(reader)
        for case,method,*values in reader:
            traces[case,method].append(values)
    traces={k:np.asarray(v,dtype=float) for k,v in traces.items()}
    if any(len(z)!=study['common_samples'] for z in traces.values()):
        raise ValueError('Unexpected number of paired ticks')
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                         'axes.titleweight':'bold','axes.titlepad':10,'axes.titlecolor':'#193753'})
    pdf = PdfPages(RESULTS/'report.pdf')
    def export(fig,name,title):
        fig.suptitle('GH02    /    '+title,fontsize=16,color='#15395a',weight='bold')
        fig.savefig(FIG/(name+'.png'),dpi=200,bbox_inches='tight')
        pdf.savefig(fig,bbox_inches='tight')
        plt.close(fig)

    summary = []
    for m in METHODS:
        z = np.concatenate([traces[c,m] for c in CASES])
        rows = [r for r in scores if r['method']==m]
        summary.append(dict(method=m,amcl_rmse_cm=rms(z[:,7]),amcl_p95_cm=np.percentile(z[:,7],95),
                            max_cm=z[:,7].max(),lateral_cm=rms(z[:,8]),yaw_deg=rms(z[:,10]),
                            cpu_pct=np.mean([r['cpu_pct'] for r in rows]),peak_mib=max(r['peak_mib'] for r in rows)))
    save('summary.csv',summary)
    fields = ['amcl_rmse_cm','amcl_p95_cm','max_cm','lateral_cm','yaw_deg','cpu_pct','peak_mib']
    table = [[METHODS[r['method']]]+[f'{r[k]:.2f}' for k in fields] for r in summary]
    header = ['Estimator','RMSE (cm)','P95 (cm)','Max (cm)','Lateral (cm)','Yaw (deg)','CPU (%)','RSS (MiB)']
    lines = ['# GH02 greenhouse localization','',
             f"Post-AMCL pose at the rear axle. Each condition contributes {study['common_samples']:,} common samples over {study['distance_m']:.2f} m. The primary result pools both cases with equal weight.",
             '', '| '+' | '.join(header)+' |','|---|'+'---:|'*7]+['| '+' | '.join(row)+' |' for row in table]
    tex = ['\\begin{tabular}{lrrrrrrr}', ' & '.join(header).replace('%','\\%')+r' \\',r'\hline']
    tex += [' & '.join(row)+r' \\' for row in table]+[r'\end{tabular}']
    (RESULTS/'table.tex').write_text('\n'.join(tex))
    fig = plt.figure(figsize=(11.7,8.3))
    def text(y,s,size=11,bold=False):
        fig.text(.035,y,s,fontsize=size,weight='bold' if bold else 'normal',color='#183651',va='top',linespacing=1.55)
    text(.90,'Post-AMCL performance   /   Equal weight for clean and noisy inputs',14,True)
    text(.84,f"Seven lanes    •    {study['distance_m']:.2f} m    •    {study['common_samples']:,} paired ticks per case    •    {study['common_pct']:.2f}% common coverage")
    ax = fig.add_axes([.03,.49,.94,.28]);ax.axis('off')
    tab = ax.table(cellText=table,colLabels=header,colWidths=[.19]+[.115]*7,bbox=[0,0,1,1],cellLoc='center')
    tab.auto_set_font_size(False);tab.set_fontsize(10)
    for (i,j),cell in tab.get_celld().items():
        cell.set_edgecolor('white')
        cell.set_facecolor('#163853' if not i else ('#e4edf3' if i%2 else '#f2f7fa'))
        if not i:cell.get_text().set_color('white')
    best = min(summary,key=lambda r:r['amcl_rmse_cm'])
    text(.44,f"Lowest pooled planar RMSE    {METHODS[best['method']]}    {best['amcl_rmse_cm']:.2f} cm",13,True)
    text(.36,'All four methods used the same frozen occupancy grid and AMCL profile at a known start.\n'
         'Errors use the latest map correction available at pose delivery and Gazebo truth at acquisition.\n'
         'Lateral and yaw columns show RMSE. CPU is the mean native estimator load relative to one core.\n'
         'RSS is the larger sampled peak across cases. Resource figures exclude AMCL and shared preprocessing.\n\n'
         'One simulated route and one seeded perturbation. These are paired observations of the same drive.\n'
         'The replay does not measure Nav2 goal completion, physical clearance or field reliability.')
    export(fig,'tables','Greenhouse localization benchmark')

    def bars(name,title,keys,labels,rows=scores):
        fig,axes=plt.subplots(1,len(keys),figsize=(12,5.2),layout='constrained',sharey=True)
        y=np.arange(4)
        for a,k,label in zip(axes,keys,labels):
            for idx,c in enumerate(CASES):
                vals=[r[k] for r in rows if r['condition']==c]
                b=a.barh(y+(idx-.5)*.36,vals,.33,color=['#357095','#d17a38'][idx],label=c.title())
                a.bar_label(b,fmt='%.2f',padding=3,fontsize=8)
            a.set_yticks(y,list(METHODS.values()))
            a.set_title(label)
            a.set_xlim(0,max(.01,a.get_xlim()[1])*1.23)
            a.grid(axis='x',alpha=.15);a.set_axisbelow(True)
        axes[0].invert_yaxis()
        axes[0].legend(loc='upper center',bbox_to_anchor=(.5,-.06),ncol=2,frameon=False)
        export(fig,name,title)
    bars('errors','Post-AMCL position error',['amcl_rmse_cm','amcl_p95_cm','amcl_max_cm'],['RMSE (cm)','95th percentile (cm)','Maximum (cm)'])
    bars('components','Error in the true vehicle frame',['lateral_rmse_cm','longitudinal_rmse_cm','yaw_rmse_deg'],['Lateral RMSE (cm)','Longitudinal RMSE (cm)','Yaw RMSE (deg)'])
    bars('cost','Native estimator resources and delivery time',['cpu_pct','peak_mib','odom_delivery_p95_s'],['CPU (% of one core)','Peak RSS (MiB)','Odometry P95 lag (s)'])
    bars('excursions','Deviation and relative motion',['over_10cm_pct','over_25cm_pct','rpe_1s_cm'],['Above 10 cm (%)','Above 25 cm (%)','1 s relative RMSE (cm)'])
    segment=[]
    for c,m in traces:
        segment.append(dict(condition=c,**{r['section']:r['rmse_cm'] for r in sections if (r['condition'],r['method'])==(c,m)}))
    bars('sections','Localization by route section',['aisles','headlands'],['Aisles · RMSE (cm)','Headland turns · RMSE (cm)'],segment)
    fig,axes=plt.subplots(2,1,figsize=(12,7),layout='constrained',sharex=True,sharey=True)
    for a,c in zip(axes,CASES):
        for m,color in zip(METHODS,COLORS):
            z=traces[c,m]
            a.plot(z[:,0],z[:,7],label=METHODS[m],lw=1,color=color)
        a.fill_between(z[:,0],0,1,where=z[:,11]>0,transform=a.get_xaxis_transform(),color='gray',alpha=.12)
        a.set(title=c.title(),ylabel='XY error (cm)')
        a.grid(alpha=.17)
    axes[0].legend(ncol=4,fontsize=9)
    axes[1].set_xlabel('Simulation time (s)   •   Shaded intervals indicate headland turns')
    export(fig,'history','Post-AMCL error over time')
    fig,axes=plt.subplots(4,2,figsize=(11,13),layout='constrained',sharex=True,sharey=True)
    vmax=max(r['amcl_max_cm'] for r in scores)
    for col,c in enumerate(CASES):
        for a,m in zip(axes[:,col],METHODS):
            z=traces[c,m]
            a.imshow(np.where(grid<0,25,grid),origin='lower',extent=(-3.5,26.5,-9.5,9.5),cmap='Greys',vmin=0,vmax=135,interpolation='nearest')
            a.plot(z[:,1],z[:,2],color='#192e45',lw=2)
            sc=a.scatter(z[:,4],z[:,5],c=z[:,7],s=4,cmap='turbo',vmin=0,vmax=vmax)
            a.set_title(METHODS[m]+'   /   '+c.title())
    fig.colorbar(sc,ax=axes.ravel().tolist(),label='Post-AMCL XY error (cm)',shrink=.8)
    fig.supxlabel('Gazebo X (m)');fig.supylabel('Gazebo Y (m)')
    export(fig,'route','Localized positions over the reference map')
    protocol = [
        'One seven-lane GH02 drive on uneven soil. A truth-guided controller collected the route.',
        'An independent LiDAR survey with Gazebo poses supplied the fixed 2.5 cm occupancy grid.',
        'The recorded world pose was projected to the rear axle. No trajectory fitting was applied.',
        'The known starting position was (2.000, −8.085) m with zero yaw. No global relocalization test.',
        'A 10 Hz grid uses only shared ticks with truth brackets ≤50 ms and pose brackets ≤500 ms.',
        'Relative position error compares 1 s displacements expressed in each starting heading.',
        'Headlands use X outside 3 to 22.5 m, excluding the entry. Lateral error uses true heading.',
        'The noisy copy retains the original ground truth, timing and ideal simulated IMU orientation.',
        'Seed 7. LiDAR radial noise σ 2 cm, 5% dropout. Wheel speed noise σ 0.02 m/s.',
        'Gyro σ 0.005 rad/s and acceleration σ 0.1 m/s² with bias walks. See study.json for parameters.',
        'KISS-ICP was tuned on the clean drive. Debug clouds were disabled for that estimator.',
        'There are no independent repeats. Differences do not establish statistical superiority.',
        'No sensor fault, simulated wheel slip injection or real vehicle test is included.']
    fig=plt.figure(figsize=(11,8))
    for i,line in enumerate(protocol):text(.90-i*.063,line,10.5)
    export(fig,'protocol','Evaluation protocol and limitations')
    fig=plt.figure(figsize=(12,7))
    text(.88,'Absolute error and one-second relative motion after AMCL',14,True)
    cols=['Input','Method','RMSE\ncm','P95\ncm','Peak\ncm','Lateral\ncm','Yaw\ndeg','RPE\ncm','Coverage\n%']
    vals=[[r['condition'].title(),METHODS[r['method']]]+[f"{r[k]:.2f}" for k in
          ['amcl_rmse_cm','amcl_p95_cm','amcl_max_cm','lateral_rmse_cm','yaw_rmse_deg','rpe_1s_cm','coverage_pct']] for r in scores]
    ax=fig.add_axes([.03,.21,.94,.58]);ax.axis('off')
    tab=ax.table(cellText=vals,colLabels=cols,colWidths=[.1,.19]+[.1]*7,bbox=[0,0,1,1],cellLoc='center')
    tab.auto_set_font_size(False);tab.set_fontsize(10)
    for (i,j),cell in tab.get_celld().items():
        cell.set_edgecolor('white')
        cell.set_facecolor('#163853' if not i else ('#e4edf3' if i<5 else '#faefdf'))
        if not i:cell.get_text().set_color('white')
    text(.15,'Coverage is measured before intersecting the valid pose timestamps. All error columns use the intersection.\nThe same terrain and vehicle trajectory are retained in both conditions.')
    export(fig,'conditions','Condition-level results')
    nav_lines=[]
    if (OUT/'navigation.json').exists():
        nav = read(OUT/'navigation.json')
        meta = manifests[nav['run']]
        if meta['map_sha256']!=study['map_sha256'] or meta['amcl_sha256']!=study['amcl_sha256']:
            raise ValueError('Live route belongs to another map or profile')
        live=np.genfromtxt(OUT/'navigation.csv',names=True,delimiter=',')
        fig,ax=plt.subplots(2,1,figsize=(11,8),layout='constrained')
        ax[0].imshow(np.where(grid<0,25,grid),origin='lower',extent=(-3.5,26.5,-9.5,9.5),cmap='Greys',vmin=0,vmax=135)
        ax[0].plot(live['truth_x'],live['truth_y'],color='#163853',lw=2.5,label='Truth')
        ax[0].plot(live['amcl_x'],live['amcl_y'],color='#d17a38',lw=1,label='AMCL')
        ax[0].set(xlabel='World X (m)',ylabel='World Y (m)')
        ax[0].legend(loc='upper left',bbox_to_anchor=(1,1))
        dt=live['stamp_s']-live['stamp_s'][0]
        ax[1].plot(dt,100*live['localization_error_m'],label='Post-AMCL localization')
        ax[1].plot(dt,100*live['plan_distance_m'],label='Truth to active plan')
        ax[1].set(xlabel='Elapsed simulation time (s)',ylabel='Distance (cm)')
        ax[1].legend();ax[1].grid(alpha=.2)
        n=sum(g['status']==4 for g in nav['goals'])
        last=nav['goals'][-1]['status']
        method=METHODS[nav['method']]
        ax[1].set_title(f"{n} of 13 planned goals succeeded   •   Last status {last}   •   {nav['length_m']:.2f} m driven")
        export(fig,'navigation',f'{method} closed-loop Nav2 trial')
        nav_lines=['','## Separate live trial','',f"{method} completed {n} of 13 planned goals. Last status {last}. Distance {nav['length_m']:.2f} m. Only attempted goals are evaluated.",
                   '','[Goal details](data/navigation.json) · [Live trace](data/navigation.csv) · [Map clearance](data/clearance.csv)']
        gaps=np.loadtxt(OUT/'clearance.csv',delimiter=',',skiprows=1)[:,1:]
        fig,ax=plt.subplots(figsize=(11,5),layout='constrained')
        ax.plot(dt,gaps,label=['Nominal footprint','6 cm padding'])
        ax.set(xlabel='Elapsed simulation time (s)',ylabel='Distance to occupied cell centers (cm)',
               title='Planar map proxy only. Unknown cells and unobserved obstacles are excluded.')
        ax.legend();ax.grid(alpha=.2)
        export(fig,'clearance',f'{method} live footprint clearance')
    if (OUT/'short_navigation.json').exists():
        short=read(OUT/'short_navigation.json')
        z=np.genfromtxt(OUT/'short_navigation.csv',names=True,delimiter=',')
        fig,ax=plt.subplots(2,1,figsize=(11,7),layout='constrained')
        ax[0].plot(z['truth_x'],z['truth_y'],label='Gazebo truth')
        ax[0].plot(z['amcl_x'],z['amcl_y'],label='AMCL')
        ax[0].scatter([g['goal_x'] for g in short['goals']],[g['goal_y'] for g in short['goals']],marker='x',color='red',label='Goals')
        ax[0].legend();ax[0].set(xlabel='X (m)',ylabel='Y (m)',title='Short mission after a 6 s initialization window. Axes use different scales.')
        dt=z['stamp_s']-z['stamp_s'][0]
        ax[1].plot(dt,100*z['localization_error_m'],label='Post-AMCL localization')
        ax[1].plot(dt,100*z['plan_distance_m'],label='Truth to active plan')
        endpoint=[100*g['true_goal_error_m']['final'] for g in short['goals']]
        count=sum(g['status']==4 for g in short['goals'])
        txt=f"{count}/{len(endpoint)} actions succeeded. True endpoint errors in cm were "+', '.join(f'{e:.2f}' for e in endpoint)+'.'
        ax[1].set(title=txt,xlabel='Elapsed simulation time (s)',ylabel='Error (cm)')
        ax[1].legend();ax[1].grid(alpha=.2)
        export(fig,'short_navigation','FAST-LIO2 short Nav2 check')
        nav_lines+=['','## Short Nav2 check','',txt,
                    f"Localization RMSE was {100*short['localization_m']['rmse']:.2f} cm. Plan distance RMSE was {100*short['plan_distance_m']['rmse']:.2f} cm. Both initialization time and goal distance changed. This short run cannot establish a causal explanation or full-route success.",
                    '','[Short goals](data/short_navigation.json) · [Short trace](data/short_navigation.csv)']
    pdf.close()
    lines+=['','## Protocol','']+['- '+s for s in protocol]
    lines+=['','## Run-level evidence','','[Eight runs](data/scores.csv) · [Error history](figures/history.png) · [Section metrics](data/sections.csv) · [Resources](figures/cost.png) · [Traces](data/traces.csv)']
    lines+=nav_lines
    lines += ['', '## Reading the results', '']
    for c in CASES:
        case_rows = [r for r in scores if r['condition']==c]
        best_case = min(case_rows,key=lambda r:r['amcl_rmse_cm'])
        tail = min(case_rows,key=lambda r:r['amcl_p95_cm'])
        lines += [f"{c.title()} replay. {METHODS[best_case['method']]} had the lowest RMSE ({best_case['amcl_rmse_cm']:.2f} cm). {METHODS[tail['method']]} had the lowest P95 ({tail['amcl_p95_cm']:.2f} cm).",'']
    lines += ['The primary score is the square root of the mean squared Euclidean position residual over both conditions. Differences in individual metrics should be interpreted alongside the full table. Calibration on measured outdoor data and independent traversals are still required.','']
    if (OUT/"navigation.json").exists():
        lines += [f"On the live segment, {nav['lethal_start_warnings']} planner warnings indicated a start in lethal space. This warning does not establish physical contact. The clearance estimate uses occupied cell centers in the saved grid and excludes unknown areas.",
                  '',nav.get('protocol',''), '']
    (RESULTS/'manuscript.md').write_text('\n'.join(lines).rstrip()+'\n')
    if not bundle:
        return
    with zipfile.ZipFile(RESULTS/'gh02_bundle.zip','w',zipfile.ZIP_DEFLATED) as archive:
        for f in sorted(RESULTS.rglob('*')):
            if f.is_file() and f.suffix!='.zip':
                archive.write(f,f.relative_to(RESULTS))
        for f in MAP.parent.glob('gh02_ground_truth.*'):
            archive.write(f,'map/'+f.name)
        for f in [PROFILE]+[PROFILE.parent/f'{m}.yaml' for m in METHODS]:
            archive.write(f,'config/'+f.name)
        for r in scores:
            archive.writestr('runs/'+r['run']+'.json',json.dumps(manifests[r['run']],indent=2))
        archive.write(HERE/'docs/REFERENCES.md','REFERENCES.md')
    with zipfile.ZipFile(RESULTS/'gh02_bundle.zip') as archive:
        if archive.testzip() is not None:
            raise ValueError('Archive failed CRC check')
