from pathlib import Path
import subprocess,json,math,sys
from PIL import Image,ImageDraw,ImageFont
import imageio_ffmpeg
root=Path('D:/Microduck/artifacts/head-references')
vid=sys.argv[1]
info=json.loads((root/(vid+'.info.json')).read_text(encoding='utf-8'))
print(json.dumps({k:info.get(k) for k in ('title','duration','fps','uploader')},ensure_ascii=True))
fps=info.get('fps',25);stride=8.;n=round(fps*stride);w,h=480,270
raw=subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(),'-v','error','-i',str(root/(vid+'.mp4')),'-vf',f'select=not(mod(n\\,{n})),scale={w}:{h}','-fps_mode','passthrough','-f','rawvideo','-pix_fmt','rgb24','pipe:1'],capture_output=True,check=True).stdout
count=len(raw)//(w*h*3);font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',17)
for first in range(0,count,12):
 sheet=Image.new('RGB',(w*3,(h+28)*4),'#20252a');draw=ImageDraw.Draw(sheet)
 for j,k in enumerate(range(first,min(first+12,count))):
  frame=Image.frombytes('RGB',(w,h),raw[k*w*h*3:(k+1)*w*h*3])
  x=(j%3)*w;y=(j//3)*(h+28)
  sheet.paste(frame,(x,y+28));draw.text((x+8,y+4),f'{vid} / {k*stride:.2f}s',font=font,fill='white')
 path=root/f'{vid}-overview-{first//12}.jpg';sheet.save(path,quality=90);print(path)
