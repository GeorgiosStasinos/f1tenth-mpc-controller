import pathlib,zipfile,io,re,json,sys
import numpy as np,pandas as pd,yaml
from scipy.spatial import cKDTree
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=pathlib.Path(sys.argv[1]); out=pathlib.Path(sys.argv[2]); out.mkdir(parents=True,exist_ok=True)
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'figure.dpi':130,'savefig.dpi':220,'axes.grid':True,'grid.alpha':.18,'svg.fonttype':'none'})
rows=[]; curves={}; configs={}; sectors=[]; checks=[]
colors=['#2563eb','#0d9488','#b45309','#7c3aed','#be123c']
def close(a): return np.r_[a,a[:1]]
def ds(p): return np.linalg.norm(np.roll(p,-1,axis=0)-p,axis=1)
def arclen(p): return np.r_[0,np.cumsum(ds(p)[:-1])]
def d1(p,h):
 m=np.roll(h,1); q=h; return (-q/(m*(m+q)))[:,None]*np.roll(p,1,axis=0)+((q-m)/(m*q))[:,None]*p+(m/(q*(m+q)))[:,None]*np.roll(p,-1,axis=0)
def curvature(p,h):
 a=d1(p,h); m=np.roll(h,1); q=h; b=2*((np.roll(p,-1,axis=0)-p)/q[:,None]-(p-np.roll(p,1,axis=0))/m[:,None])/(m+q)[:,None]; return (a[:,0]*b[:,1]-a[:,1]*b[:,0])/np.maximum(np.linalg.norm(a,axis=1),1e-8)**3
def sample(p):
 h=ds(p); s=arclen(p); x=np.arange(0,h.sum(),.05); return np.column_stack([np.interp(x,np.r_[s,h.sum()],close(p[:,i])) for i in [0,1]])
def save(fig,folder,name):
 fig.tight_layout(); fig.savefig(folder/(name+'.png'),bbox_inches='tight'); fig.savefig(folder/(name+'.svg'),bbox_inches='tight'); plt.close(fig)
def timeint(p,v): return float(np.sum(2*ds(p)/(v+np.roll(v,-1))))
for d in sorted(root.iterdir()):
 if not d.is_dir(): continue
 mapname=d.name; cfg=yaml.safe_load(next(d.glob('*.yaml')).read_text())['mpc_controller']['ros__parameters']; configs[mapname]=cfg
 for p in sorted(d.glob('*.zip')):
  secondary=mapname=='Silverstone' and '62_65' in p.name; key=mapname+('_baseline' if secondary else ''); folder=out/key; folder.mkdir(exist_ok=True)
  z=zipfile.ZipFile(p); n=z.namelist(); names={pathlib.PurePosixPath(x).name:x for x in n if x.endswith('.csv')}; read=lambda x:pd.read_csv(z.open(names[x])); a=read('lap_summary.csv'); diag=read('lap_diagnostics.csv'); j=a.merge(diag,on='lap_idx',validate='one_to_one'); v=j[j.stored_in_memory==1]; best=v.loc[v.lap_time_sec.idxmin()]; late=j.tail(30).query('stored_in_memory == 1'); i0=float(j.iloc[0].lap_time_sec); b=float(best.lap_time_sec); k=int(best.lap_idx)
  txt=next(x for x in d.glob('*.txt') if ('62_65' in x.name)==secondary).read_text(errors='replace') if mapname=='Silverstone' else next(d.glob('*.txt')).read_text(errors='replace')
  loglaps=re.findall(r'Lap (\d+) (not stored|stored) \| time=([\d.]+)s',txt); logdict={int(i):(st,float(t)) for i,st,t in loglaps}; common=[r for r in a.itertuples() if r.lap_idx in logdict]; mismatch=sum(abs(r.lap_time_sec-logdict[r.lap_idx][1])>.00051 or (logdict[r.lap_idx][0]=='stored')!=bool(r.stored_in_memory) for r in common)
  freeze=None
  if '[LINE-FROZEN]' in txt:
   idx=txt.index('[LINE-FROZEN]'); following=re.search(r'Lap (\d+) (?:not stored|stored) \| time=',txt[idx:]); freeze=int(following[1]) if following else None
  cc=pd.read_csv(next(d.glob('*centerline.csv'))).to_numpy(float); c=cc[:,:2]; h=ds(c); s=arclen(c); L=h.sum(); tang=d1(c,h); th=np.arctan2(tang[:,1],tang[:,0]); normal=np.column_stack([-np.sin(th),np.cos(th)])
  rr=np.loadtxt(next(d.glob('*raceline.csv')),delimiter=';',comments='#'); ref=rr[:,1:3]; rv=rr[:,5]; refT=timeint(ref,rv)
  linefiles=sorted(x for x in names if x.startswith('best_line_after_lap_')); speedfiles=sorted(x for x in names if x.startswith('speed_profile_after_lap_')); candfiles=sorted(x for x in names if x.startswith('candidate_line_lap_')); num=lambda x:int(re.search(r'(\d+)\.csv$',x)[1]); line=read(linefiles[-1]); vf=read(speedfiles[-1]); assert np.allclose(line.s,s) and np.allclose(vf.s,s); ey=line.ey_ref.to_numpy(); vp=vf.vx_ref.to_numpy(); learned=c+normal*ey[:,None]; kl=curvature(learned,h); kc=curvature(c,h)
  sam=sample(learned); rsam=sample(ref); dd=cKDTree(rsam).query(sam)[0]; dd2=cKDTree(sam).query(rsam)[0]; rms=float(np.sqrt((np.mean(dd**2)+np.mean(dd2**2))/2)); changes=[]; last=None
  for f in linefiles:
   val=read(f).ey_ref.to_numpy(); changes.append((num(f),0 if last is None else float(np.max(np.abs(val-last))))); last=val
  change=pd.DataFrame(changes,columns=['lap_idx','max_line_delta_m']); finalchange=int(change.loc[change.max_line_delta_m>1e-8,'lap_idx'].max()) if (change.max_line_delta_m>1e-8).any() else 0
  trialkeep=txt.count('[VEL-SECTOR-KEEP]'); trialrev=txt.count('[VEL-SECTOR-REVERT]'); tr=txt.count('[VEL-SECTOR-TRIAL]'); record_events=[x for x in txt.splitlines() if f'lap={k} ' in x and ('[VEL-SECTOR-KEEP]' in x or '[VEL-SECTOR-REVERT]' in x)]
  tefiles=sorted(x for x in names if x.startswith('lap_telemetry_')); missing=sorted(set(a.lap_idx)-{num(x) for x in tefiles}); bestte=read(f'lap_telemetry_{k:03d}.csv'); initte=read('lap_telemetry_000.csv')
  # Audit the spatial tracking error using live reference and final 30 valid laps.
  late_te=pd.concat([read(f'lap_telemetry_{i:03d}.csv') for i in late.lap_idx if f'lap_telemetry_{i:03d}.csv' in names],ignore_index=True); late_te['bin']=(late_te.s//10).astype(int); late_te['e2']=(late_te.ey-late_te.ey_ref_live)**2; late_te['v2']=(late_te.vx-late_te.vx_ref_live)**2
  spatial=late_te.groupby('bin').agg(ey2=('e2','mean'),vx2=('v2','mean'),actual_v=('vx','mean'),ref_v=('vx_ref_live','mean'),samples=('s','size')).reset_index(); spatial['s_start']=10*spatial.bin; spatial['ey_rms']=np.sqrt(spatial.ey2); spatial['vx_rms']=np.sqrt(spatial.vx2)
  # Reconstruct full-footprint off-track classification using the uploaded YAML and prior code definition; audit against summary.
  offbins=np.zeros(int(np.ceil(L/10)),int); perlap=[]; allsamples=0
  for f in tefiles:
   t=read(f); allsamples+=len(t); ts=t.s.to_numpy()%L; e=t.ey.to_numpy(); ep=t.epsi.to_numpy(); wl=np.interp(ts,np.r_[s,L],close(cc[:,3])); wr=np.interp(ts,np.r_[s,L],close(cc[:,2])); extent=.5*cfg.get('vehicle_width',.31)*np.abs(np.cos(ep))+.5*cfg.get('vehicle_length',.58)*np.abs(np.sin(ep)); tol=cfg['out_of_track_tol']; mask=(e-extent>wl+tol)|(e+extent<-wr-tol); offbins+=np.bincount(np.minimum((ts[mask]//10).astype(int),len(offbins)-1),minlength=len(offbins)); perlap.append((num(f),mask.mean()))
  of=pd.DataFrame(perlap,columns=['lap_idx','reconstructed']); of=of.merge(a[['lap_idx','out_of_track_ratio']],on='lap_idx'); offdiff=int((abs(of.reconstructed-of.out_of_track_ratio)>1e-8).sum()); spatial['map']=key; sectors.append(spatial); of.to_csv(folder/'offtrack_audit.csv',index=False)
  rec={'map':key,'run_archive':p.name,'laps':len(a),'valid':len(v),'invalid':len(a)-len(v),'valid_pct':100*len(v)/len(a),'initial_s':i0,'best_s':b,'best_lap_idx':k,'gain_s':i0-b,'gain_pct':100*(1-b/i0),'ref_integral_s':refT,'gap_s':b-refT,'gap_pct':100*(b/refT-1),'center_length_m':L,'learned_length_m':ds(learned).sum(),'ref_length_m':ds(ref).sum(),'learned_vs_ref_rms_m':rms,'learned_max_abs_curvature':abs(kl).max(),'ref_max_abs_curvature_csv':abs(rr[:,4]).max(),'final_profile_integral_s':timeint(learned,vp),'final_speed_snapshot_lap':num(speedfiles[-1]),'last_line_change_lap':finalchange,'freeze_log_lap':freeze,'velocity_updates':int(a.velocity_profile_updated.sum()),'accepted_new_best_flag':int(a.accepted_new_best.sum()),'qp_fail_laps':int((a.fail_ratio>0).sum()),'midlap_reference_change_laps':int(diag.reference_changed_midlap.sum()),'late_valid':len(late),'late_median_s':late.lap_time_sec.median(),'late_ey_rms_m':late.ey_rms.median(),'late_vx_rms_mps':late.vx_error_rms.median(),'late_epsi_rms_rad':late.epsi_rms.median(),'late_qp_fail_laps':int((j.tail(30).fail_ratio>0).sum()),'best_lap_ref_changed':int(best.reference_changed_midlap),'best_lap_ey_rms_m':best.ey_rms,'best_lap_vx_rms_mps':best.vx_error_rms,'trials':tr,'keep':trialkeep,'revert':trialrev,'skip_no_sector':txt.count('no untried safe sector'),'skip_blocked_limits':txt.count('longitudinal/curvature limits blocked'),'candidate_files':len(candfiles),'telemetry_missing':str(missing),'log_lap_matches':len(common),'log_lap_mismatches':mismatch,'offtrack_reconstruction_mismatches':offdiff,'record_trial_event': ' | '.join(record_events)}
  for count in [10,25,50,100,150,175,200,300]:
   if len(a)>=count: rec[f'best_first_{count}']=float(a.iloc[:count].best_lap_time_sec.iloc[-1]);rec[f'gain_pct_first_{count}']=100*(1-rec[f'best_first_{count}']/i0)
  rows.append(rec); curves[key]=a; j.to_csv(folder/'lap_metrics.csv',index=False); change.to_csv(folder/'geometry_history.csv',index=False); spatial.to_csv(folder/'sector_tracking.csv',index=False)
  pd.DataFrame({'s_center_m':s,'center_x':c[:,0],'center_y':c[:,1],'learned_x':learned[:,0],'learned_y':learned[:,1],'ey_ref':ey,'vx_ref':vp,'learned_curvature':kl,'center_curvature':kc}).to_csv(folder/'final_geometry_speed.csv',index=False)
  # Project reference samples to closest centerline segment (all segments, batched).
  proj=[]; seg=np.roll(c,-1,axis=0)-c
  for batch in np.array_split(ref,max(1,len(ref)//100)):
   rel=batch[:,None,:]-c[None,:,:]; frac=np.clip(np.sum(rel*seg[None,:,:],axis=2)/h**2,0,1); dist=np.sum((rel-frac[:,:,None]*seg[None,:,:])**2,axis=2); ix=dist.argmin(axis=1); proj.extend((s[ix]+frac[np.arange(len(ix)),ix]*h[ix])%L)
  proj=np.asarray(proj); order=np.argsort(proj); pd.DataFrame({'s_center_projected_m':proj,'x':ref[:,0],'y':ref[:,1],'vx_ref':rv}).to_csv(folder/'reference_projected.csv',index=False)
  fig,ax=plt.subplots(figsize=(8,6)); ax.plot(*close(c+normal*cc[:,3,None]).T,color='#777777',lw=.8,label='Centerline-derived boundaries');ax.plot(*close(c-normal*cc[:,2,None]).T,color='#777777',lw=.8); ax.plot(*close(c).T,'--',color='#999999',lw=.9,label='Centerline');ax.plot(*close(ref).T,color='#d97706',lw=1.2,label='Reference raceline');ax.plot(*close(learned).T,color='#2563eb',lw=1.4,label='Final learned line'); ax.scatter(*c[0],s=18,color='black',label='Start / finish'); ax.set_aspect('equal');ax.set(xlabel='x [m]',ylabel='y [m]',title=f'{key} | final saved racing line');ax.legend(fontsize=8,loc='upper center',bbox_to_anchor=(.5,-.15),ncol=2);save(fig,folder,'01_racing_lines')
  fig,ax=plt.subplots(figsize=(9,4)); ax.scatter(v.lap_idx,v.lap_time_sec,s=5,alpha=.35,label='Valid laps'); bad=j[j.stored_in_memory==0]; ax.scatter(bad.lap_idx,bad.lap_time_sec,s=6,alpha=.35,color='#dc2626',label='Invalid laps');ax.plot(a.lap_idx,a.best_lap_time_sec,color='#2563eb',lw=1.8,label='Running best');ax.axhline(refT,color='#d97706',ls='--',label='Reference integral (not driven)');ax.scatter(k,b,s=30,color='#16a34a',zorder=4);ax.set(xlabel='Lap index (zero-based)',ylabel='Lap time [s]',title=f'{key} | lap-time learning');ax.legend(fontsize=8);save(fig,folder,'02_learning_curve')
  fig,ax=plt.subplots(figsize=(10,4)); ax.plot(initte.s,initte.vx_ref_live,color='#9ca3af',lw=.9,label='Initial live reference');ax.plot(proj[order],rv[order],color='#d97706',lw=1.1,label='Reference raceline speed (projected)');ax.plot(s,vp,color='#2563eb',lw=1.5,label='Final retained profile');ax.scatter(bestte.s,bestte.vx,s=4,color='#15803d',alpha=.45,label='Actual speed on record lap');ax.set(xlabel='Centerline progress s [m]',ylabel='Speed [m/s]',title=f'{key} | speed profiles');ax.legend(fontsize=8,ncol=2);save(fig,folder,'03_speed_profiles')
  fig,ax=plt.subplots(figsize=(10,4));ax.plot(s,kc,color='#9ca3af',lw=.8,label='Centerline (Cartesian derivative)');ax.plot(proj[order],rr[order,4],color='#d97706',lw=1,label='Reference (supplied curvature)');ax.plot(s,kl,color='#2563eb',lw=1,label='Learned (Cartesian derivative)');ax.set(xlabel='Centerline progress s [m]',ylabel='Signed curvature [1/m]',title=f'{key} | curvature');ax.legend(fontsize=8);save(fig,folder,'04_curvature')
  fig,ax=plt.subplots(figsize=(10,4));ax.plot(spatial.s_start+5,spatial.ey_rms*100,color='#2563eb',marker='.',label='Lateral error');ax.set(xlabel='Centerline sector [m]',ylabel='Lateral RMS [cm]',title=f'{key} | last 30 laps, valid only');ax2=ax.twinx();ax2.plot(spatial.s_start+5,spatial.vx_rms,color='#d97706',marker='.',label='Speed error');ax2.set_ylabel('Velocity RMS [m/s]');ax2.grid(False);ax.legend(loc='upper left',fontsize=8);ax2.legend(loc='upper right',fontsize=8);save(fig,folder,'05_tracking_by_sector')
  fig,ax=plt.subplots(figsize=(9,4));ax.plot(change.lap_idx,change.max_line_delta_m,color='#2563eb',label='Max saved line change');ax.set(xlabel='Lap index',ylabel='Maximum offset change [m]',title=f'{key} | geometry and speed updates');ax2=ax.twinx();ax2.plot(a.lap_idx,a.velocity_profile_updated.cumsum(),color='#d97706',label='Cumulative velocity update flags');ax2.set_ylabel('Cumulative updates');ax2.grid(False);ax.legend(loc='upper left',fontsize=8);ax2.legend(loc='upper right',fontsize=8);save(fig,folder,'06_learning_updates')
  fig,ax=plt.subplots(figsize=(9,4));ax.bar(np.arange(len(offbins))*10,offbins,width=9,align='edge',color='#b45309');ax.set(xlabel='Centerline sector [m]',ylabel='Reconstructed off-track samples',title=f'{key} | off-track spatial distribution ({offdiff} lap-ratio mismatches)');save(fig,folder,'07_offtrack_reconstructed')
  print(key,rec,flush=True)
summary=pd.DataFrame(rows);summary.to_csv(out/'summary_all_runs.csv',index=False); main=summary[~summary['map'].str.endswith('_baseline')]; main.to_csv(out/'summary_five_tracks.csv',index=False); pd.DataFrame(configs).to_csv(out/'uploaded_yaml_comparison.csv');pd.concat(sectors).to_csv(out/'all_sector_tracking.csv',index=False)
fig,ax=plt.subplots(figsize=(10,5));
for (key,a),color in zip([(k,v) for k,v in curves.items() if not k.endswith('_baseline')],colors): ax.plot(a.lap_idx,100*(1-a.best_lap_time_sec/a.iloc[0].lap_time_sec),label=key,color=color,lw=1.5)
ax.set(xlabel='Lap index',ylabel='Reduction from initial lap [%]',title='Five-track online learning | complete selected runs');ax.legend();save(fig,out,'comparison_learning')
fig,ax=plt.subplots(figsize=(9,4));
for (key,a),color in zip([(k,v) for k,v in curves.items() if not k.endswith('_baseline')],colors): ax.plot(a.lap_idx.iloc[:175],100*(1-a.best_lap_time_sec.iloc[:175]/a.iloc[0].lap_time_sec),label=key,color=color,lw=1.5)
ax.set(xlabel='Lap index',ylabel='Reduction from initial lap [%]',title='Common evaluation horizon | first 175 laps');ax.legend();save(fig,out,'comparison_first_175')
fig,ax=plt.subplots(figsize=(9,4)); ax.bar(main['map'],main.gain_pct,color='#2563eb');ax.set(ylabel='Lap-time reduction [%]',title='Best valid lap vs initial lap'); ax.bar_label(ax.containers[0],fmt='%.2f%%');ax.set_ylim(0,28);save(fig,out,'comparison_improvement')
fig,ax=plt.subplots(figsize=(9,4));ax.bar(main['map'],main.valid_pct,color='#0d9488',label='Valid');ax.bar(main['map'],100-main.valid_pct,bottom=main.valid_pct,color='#d1d5db',label='Invalid');ax.set(ylabel='Share of completed laps [%]',title='Lap validity across selected runs',ylim=(0,107));ax.legend();save(fig,out,'comparison_validity')
