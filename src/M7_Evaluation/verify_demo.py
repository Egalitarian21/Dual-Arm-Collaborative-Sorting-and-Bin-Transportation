"""Validate the local recording and generate the README preview."""
import json
import subprocess
from pathlib import Path

root = Path(__file__).resolve().parent
results = root.parents[1]/'results'/'M7_Evaluation'
video = root/'demo.mp4'
for filename in ('batch.json','forces.csv'):
    assert (results/'demo'/filename).read_bytes()==(results/'dynamic_predict_7'/filename).read_bytes(),filename
batch = json.loads((results/'demo/batch.json').read_text())
assert batch['ok'] and batch['final']==7
streams = json.loads(subprocess.check_output([
    'ffprobe','-v','error','-show_streams','-of','json',str(video)]))['streams']
stream, = streams
assert (stream['codec_name'],stream['width'],stream['height'],stream['r_frame_rate'])==('h264',1280,720,'25/1')
assert abs(int(stream['nb_frames'])/25-batch['seconds']/2)<.041
subprocess.run(['ffmpeg','-v','error','-xerror','-i',str(video),'-f','null','-'],check=True)
frames = [round(int(stream['nb_frames'])*f) for f in (.072,.417,.776,.987)]
select = '+'.join(f'eq(n,{i})' for i in frames)
subprocess.run(['ffmpeg','-v','error','-y','-i',str(video),'-vf',
                f"select='{select}',scale=550:-2,tile=2x2",'-frames:v','1',str(results/'filmstrip.png')],check=True)
print('Verified seed 7, full decode, matching batch and sorting traces.',stream['nb_frames'],'frames')
