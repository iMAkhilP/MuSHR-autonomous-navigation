"""Screen-space replay telemetry, separate from the physical viewport."""
from math import degrees

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps

from .overlays import STYLES


class TelemetryPanel:
    def __init__(self, width, height, metadata, sparse=False):
        self.width,self.height = width,height
        self.scale = min(height/720,width/340)
        self.navigation = metadata.get("application")=="navigate"
        self.sparse = sparse
        self.normal = self.font("segoeui.ttf",18)
        self.small = self.font("segoeui.ttf",15)
        self.bold = self.font("segoeuib.ttf",18)
        self.large = self.font("segoeuib.ttf",30)
        self.legend = set()

    def font(self, name, size):
        size = max(7,round(size*self.scale))
        try:
            return ImageFont.truetype(name,size)
        except OSError:
            return ImageFont.load_default(size=size)

    def compose(self, view, row, drawn, time, state_time, interpolate):
        self.legend.update(drawn)
        img = Image.new("RGB",(view.width+self.width,self.height),"#101a27")
        img.paste(view,(0,0))
        draw = ImageDraw.Draw(img)
        x0 = view.width
        draw.line((x0,0,x0,self.height),fill="#344960")
        tint = "#a8bacc"

        def text(x,y,value,font=self.normal,fill="#eef4fb"):
            draw.text((x0+x*self.scale,y*self.scale),value,font=font,fill=fill)

        text(22,19,"MuSHR replay",self.bold)
        text(22,56,f"{time:06.2f} s",self.large)
        mode = "Interpolated display" if interpolate else f"Physics state {state_time:.3f} s"
        text(22,99,mode,self.small,tint)
        if self.sparse:
            text(22,119,"Sparse source recording",self.small,"#ffc87b")

        state = row.get("status","")
        event = row.get("event")
        if row.get("completed"):
            phase = "Completed"
        elif state in ("hold","end","stopped"):
            phase = "Stopping"
        elif state=="safe_stop":
            phase = "Safety stop"
        elif state in ("blocked","emergency"):
            phase = "Route blocked" if state=="blocked" else "Obstacle detected"
        elif event=="obstructed_bypass":
            phase = "Obstacle · replanning"
        elif event in ("rejoined","recovery_connector"):
            phase = "Rejoining reference"
        else:
            phase = "Bypassing obstacle" if row.get("bypass") else "Tracking"
        text(22,139,phase,self.bold)
        reason = row.get("reason","")
        if state:
            detail = state if not reason or reason=="tracking" else f"{state} · {reason}"
            while len(detail)>5 and self.small.getlength(detail)>self.width-40*self.scale:
                detail = detail[:-2].rstrip()+"…"
            text(22,168,detail,self.small,tint)

        estimate = row.get("ekf")
        speed = float(estimate[3]) if estimate is not None and len(estimate)>3 else row.get("speed")
        y = 207
        if speed is not None:
            source = "EKF" if self.navigation else "physical"
            text(22,y,f"{speed:+.2f} m/s",self.bold)
            text(154,y+2,f"{source} speed",self.small,tint)
            y += 38
        for key in ("odometry","ekf"):
            values = row.get(key)
            if values is None:
                if key=="odometry" and self.navigation:
                    text(22,y,"Raw odometry unavailable",self.small,tint)
                    y += 29
                continue
            label = STYLES[key][0]
            if key=="odometry" and len(values)>3:
                label += f"  {values[3]:+.2f} m/s"
            text(22,y,label,self.bold)
            text(22,y+25,f"x {values[0]:+.2f}   y {values[1]:+.2f} m   {degrees(values[2]):+.0f}°",
                 self.small,tint)
            y += 55

        y = max(y+12,356)
        text(22,y,"TRAJECTORIES AND OBSERVATIONS",self.small,tint)
        for i,key in enumerate(k for k in STYLES if k in self.legend):
            label,rgba,style,_ = STYLES[key]
            color = tuple(round(v*255) for v in rgba[:3])
            if key=="reference" and not self.navigation:
                label = "Reference"
            x = 22+162*(i%2)
            legend_y = y+29+24*(i//2)
            self.legend_symbol(draw,x0+x*self.scale,(legend_y+10)*self.scale,style,color)
            text(x+35,legend_y,label,self.small,"#eef4fb" if key in drawn else "#7c90a5")

        if "camera_image" in row:
            text(22,495,f"RGB  {row['camera_time']:.2f} s",self.small,tint)
            photo = ImageOps.contain(row["camera_image"],(self.px(144),self.px(140)))
            img.paste(photo,(x0+self.px(22)+(self.px(144)-photo.width)//2,
                             self.px(523)+(self.px(140)-photo.height)//2))
        if "lidar_points" in row:
            n = len(row["lidar_points"])
            text(184,495,"Current LiDAR scan",self.small,tint)
            self.scan_inset(img,x0+self.px(184),self.px(523),row["lidar_points"])
            text(184,672,f"{row['lidar_rendered']}/{n} rendered",self.small,tint)
        return img

    def px(self, value):
        return max(1,round(value*self.scale))

    def legend_symbol(self, draw, x, y, style, color):
        if style=="circle":
            r = self.px(4)
            cx = x+self.px(14)
            draw.ellipse((cx-r,y-r,cx+r,y+r),fill=color)
        elif style=="markers":
            r = self.px(2)
            for j in (4,14,24):
                cx = x+self.px(j)
                draw.ellipse((cx-r,y-r,cx+r,y+r),fill=color)
        elif style=="dash":
            for j in (0,10,20):
                draw.line((x+self.px(j),y,x+self.px(j+6),y),fill=color,width=self.px(2))
        else:
            draw.line((x,y,x+self.px(28),y),fill=color,width=self.px(2))

    def scan_inset(self, img, x, y, points):
        """Show the full current map-frame scan even outside the 3D camera viewport."""
        width,height = self.px(144),self.px(140)
        tile = Image.new("RGB",(width,height),"#192637")
        draw = ImageDraw.Draw(tile)
        draw.rectangle((0,0,width-1,height-1),outline="#344960")
        if len(points):
            xy = points[:,:2]
            lo,hi = xy.min(axis=0),xy.max(axis=0)
            scale = min(width,height)*.88/max(float((hi-lo).max()),.05)
            pixels = (xy-(lo+hi)/2)*[scale,-scale]+[width/2,height/2]
            r = self.px(1)
            for px,py in pixels:
                draw.ellipse((px-r,py-r,px+r,py+r),fill="#ff4c52")
        img.paste(tile,(x,y))
