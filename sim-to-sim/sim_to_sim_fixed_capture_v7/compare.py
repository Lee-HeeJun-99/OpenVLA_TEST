import os,json,hashlib,traceback
from pathlib import Path
import numpy as np
from PIL import Image
import pair_poses as pp
r=Path(os.environ['OUT']); th=pp.read(r/'previous_prephysics_summary.json')['thresholds']; rows=[]
for x in pp.read(r/'fresh_capture.json'):
    row=dict(task=x['task'],phase=x['phase'],views={},physics_ticks=x['physics_ticks']); rows.append(row)
    try:
        folder=r/'fresh'/(x['task']+'_'+x['phase']); xml=folder/'state.xml'; poses,table,objs=pp.state_to_xml(x['state'],xml)
        row.update(poses=poses,table=table,objects=objs)
        row['geometry_pass']=all(v['position_mm']<=th['world_fk_position_mm'] and v['rotation_deg']<=th['world_fk_rotation_deg'] and v['base_relative']['position_mm']<=th['base_relative_fk_position_mm'] and v['base_relative']['rotation_deg']<=th['base_relative_fk_rotation_deg'] for v in poses.values())
        assert row['geometry_pass'], 'Geometry gate failed; RGB comparison blocked'
        for cam,v in x['views'].items():
            a=np.asarray(Image.open(r/v['image']).convert('RGB')); assert hashlib.sha256(a.tobytes()).hexdigest()==v['sha256']
            dst=folder/(cam+'_mj.png'); pp.render(xml,cam,dst); b=np.asarray(Image.open(dst).convert('RGB')); met=pp.rgbmetrics(a,b)
            row['views'][cam]=dict(metrics=met,regions=pp.regions(x['state'],np.asarray(v['K']),a,b,cam),rgb_pass=met['rgb_mae']<=th['diagnostic_rgb_mae'] and abs(met['relative_luma_error'])<=th['diagnostic_rgb_relative_luma'],source_K=v['K'],source_clipping=v['clipping_range'])
            montage=Image.new('RGB',(2560,720)); montage.paste(Image.fromarray(a),(0,0)); montage.paste(Image.fromarray(b),(1280,0)); montage.save(folder/(cam+'_comparison.jpg'),quality=90)
    except Exception as e: row['error']=repr(e); row['traceback']=traceback.format_exc()
    (r/'fixed_summary.json').write_text(json.dumps(dict(rows=rows,approved_for_physics_alignment=False,scope='explicit Isaac tensor-to-USD session bridge and zero-step replay; native sync and rendered robot pose not independently verified; depth, HDR, distortion, cooked collision and exact exposure not verified'),indent=2,allow_nan=False))
    print(row['task'],row['phase'],row.get('geometry_pass'),row.get('error',''),flush=True)
assert len(rows)==9 and all('error' not in x and len(x['views'])==2 for x in rows)
