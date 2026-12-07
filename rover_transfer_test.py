"""Run with python3 next to rover_lab.html and rover_controller.py. Requires Node."""
import json
import math
import subprocess
from pathlib import Path
from rover_controller import Controller, TICK

SENSORS = [(130-12*(y/51)**2,y) for y in [-51+i*102/15 for i in range(16)]]

def drive(w, controller, varied):
    x,y = w['start']
    angle = left = right = dl = dr = 0.
    gain = 1 + ((w['seed']%5)-2)*.006 if varied else 1
    shift = ((w['seed']%3)-1)*1.5 if varied else 0
    for step in range(9001):
        c,s = math.cos(angle), math.sin(angle)
        nearby = [rect for rect in w['rects'] if rect[0]-165<=x<=rect[2]+165 and rect[1]-165<=y<=rect[3]+165]
        bits = []
        for u,v in SENSORS:
            px,py = x+c*u-s*(v+shift), y+s*u+c*(v+shift)
            bits.append(any(l<=px<=r and b<=py<=t for l,b,r,t in nearby))
        t = step*.02
        vl,vr = controller.update(t,bits,(round(dl/TICK),round(dr/TICK)))
        if controller.mode in ('finished','timeout','mismatch'):
            status = controller.mode
            gx,gy = w['goal']
            if status=='finished' and max(abs(x+c*130-gx),abs(y+s*130-gy))>w['box']/2:
                status='false finish'
            return [status,round(t,2)]
        left += max(-20,min(20,vl-left))
        right += max(-20,min(20,vr-right))
        dl += left*.02
        dr += right*.02
        yaw = (right*gain-left)*.02/146
        dist = (left+right*gain)*.01
        x += dist*math.cos(angle+yaw/2)
        y += dist*math.sin(angle+yaw/2)
        angle += yaw

def main():
    html = Path(__file__).with_name('rover_lab.html').read_text()
    source = html.split('<script>')[1].split('class Brain')[0]
    generate = """
for(let seed of [1,2,3,4,101,102,103,104,...Array.from({length:24},(_,i)=>501+i)]){
 let w=makeWorld(seed,'Loop challenge');
 console.log(JSON.stringify({seed,rects:w.rects,start:w.point(0),goal:w.point(w.goal),box:w.box}))
}
"""
    for line in subprocess.check_output(['node','-e',source+generate],text=True).splitlines():
        w = json.loads(line)
        varied = w['seed']>=501
        dry = Controller()
        result = drive(w,dry,varied)
        row = dict(seed=w['seed'],varied=varied,dry=result)
        if result[0]=='finished':
            plan = dry.replay_plan()
            for mode in ['reactive','predictive']:
                row[mode] = drive(w,Controller(plan,mode=='predictive'),varied)
        if w['seed']==3:
            row['left_hand_control'] = drive(w,Controller(policy='left'),False)
        print(json.dumps(row),flush=True)

if __name__=='__main__':
    main()
