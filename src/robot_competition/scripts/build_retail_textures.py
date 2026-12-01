
"""Build the three fixed-size retail label atlases; no additional runtime geometry."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
ROOT=Path(__file__).resolve().parents[1]/"assets/supermarket"
FONT="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
def font(size): return ImageFont.truetype(FONT,size)
def sign(filename,title,subtitle):
 im=Image.new("RGB",(512,128),"#ef7c36");d=ImageDraw.Draw(im)
 d.rectangle((0,108,512,128),fill="#a64224")
 d.text((24,8),title,font=font(43),fill="white")
 d.text((27,68),subtitle,font=font(22),fill="#fff6dc")
 im.save(ROOT/filename)
sign("food.png","休闲食品  SNACKS","饼干 / 谷物 / 饮料")
sign("checkout.png","收银台  CHECKOUT","欢迎光临  ·  WELCOME")
im=Image.new("RGB",(512,512),"#ebe7df");d=ImageDraw.Draw(im)
colors=["#cc5346","#e4b34e","#5088a0","#738c52","#c6814b","#8b7396","#64a49a","#d87687"]
names=["OATS","RICE","MILK","TEA","CHIPS","COCOA","JUICE","SNACK"]
for row in range(3):
 top=12+row*167
 d.rectangle((0,top,511,top+135),fill="#dad8d0")
 for col in range(8):
  x=7+col*63;h=102-((col+row)%3)*9;y=top+128-h
  color=colors[(col+row*3)%8]
  d.rectangle((x,y,x+47,top+128),fill=color)
  d.rectangle((x+4,y+8,x+43,y+13),fill="#fff2d1")
  d.rectangle((x+4,y+31,x+43,y+66),fill="#faf5e8")
  d.text((x+6,y+39),names[(col+row)%8],font=font(10),fill="#303b44")
  d.ellipse((x+14,y+73,x+34,y+93),fill="#edd69e")
  d.rectangle((x,top+138,x+48,top+158),fill="#fffaf0")
  d.text((x+4,top+139),"¥"+str(6+col+row)+".9",font=font(12),fill="#3d4043")
 d.rectangle((0,top+162,511,top+166),fill="#a1a5aa")
im.save(ROOT/"products.png")
