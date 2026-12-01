"""Prepare the Chinese captions and contact legend for the concept video."""

from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


HERE = Path(__file__).resolve().parent
FONT = "C:/Windows/Fonts/msyh.ttc"
REGULAR = ImageFont.truetype(FONT,20,index=0)
LARGE = ImageFont.truetype(FONT,31,index=0)
HEADER = ImageFont.truetype(FONT,24,index=0)
BG = (19,32,46,255)
TEXT = (242,246,249,255)
MUTED = (187,207,222,255)
TEAL = (88,215,209,255)
GREEN = (120,248,165,255)
RED = (255,112,85,255)
AMBER = (255,199,81,255)


def titles():
    image = Image.new("RGBA",(1280,720),(0,0,0,0))
    draw = ImageDraw.Draw(image)
    draw.rectangle((0,0,1279,39),fill=BG)
    draw.rectangle((0,358,1279,401),fill=BG)
    draw.rectangle((0,0,5,39),fill=TEAL)
    draw.rectangle((0,358,5,401),fill=AMBER)
    draw.text((26,2),"本方案｜悬架活动",font=HEADER,fill=TEXT)
    draw.text((26,362),"对照工况｜悬架锁定",font=HEADER,fill=TEXT)
    draw.text((1254,7),"← 前进     同一路面 · 相同速度     45 mm 凸起 / 33 mm 浅坑",
              font=REGULAR,fill=MUTED,anchor="ra")
    draw.ellipse((994,372,1005,383),fill=GREEN)
    draw.text((1015,365),"轮地接触",font=REGULAR,fill=TEXT)
    draw.line((1135,370,1135,386),fill=RED,width=4)
    draw.text((1146,365),"轮地间隙",font=REGULAR,fill=TEXT)
    image.save(HERE/"comparison_titles.png")


def opening():
    image = Image.new("RGBA",(1280,720),(0,0,0,0))
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((27,24,370,113),radius=12,fill=(19,32,46,240))
    draw.rectangle((28,33,33,104),fill=AMBER)
    draw.text((53,33),"舵轮独立转向",font=LARGE,fill=TEXT)
    draw.text((54,79),"夹爪端为车头 · 箭头标出舵轮朝向",font=REGULAR,fill=MUTED)
    image.save(HERE/"steering_title.png")


if __name__ == "__main__":
    titles()
    opening()
