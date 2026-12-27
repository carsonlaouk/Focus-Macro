"""Local subject stabilizer. Coordinates in the UI refer to the reduced tracking frame."""
import math, os, queue, subprocess, tempfile, threading
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import cv2 as cv
import numpy as np
import imageio_ffmpeg

def read_source(path):
    cap = cv.VideoCapture(str(path))
    if not cap.isOpened():
        raise ValueError("Cannot open the video. Check the file path and format.")
    return cap

def detect(frame, later):
    h,w = frame.shape[:2]
    hue,sat,val=cv.split(cv.cvtColor(frame,cv.COLOR_BGR2HSV))
    warm=np.uint8(((hue<30)|(hue>169))&(sat>80)&(val>60))
    filled=cv.morphologyEx(warm,cv.MORPH_CLOSE,np.ones((7,7),np.uint8))
    shells=[]
    for contour in cv.findContours(filled,cv.RETR_EXTERNAL,cv.CHAIN_APPROX_SIMPLE)[0]:
        x,y,a,b=cv.boundingRect(contour)
        area=cv.contourArea(contour)
        if min(a,b)<18 or not .001*w*h<area<.7*w*h: continue
        if area/(a*b)<.52 or min(a,b)/max(a,b)<.45: continue
        if warm[y:y+b,x:x+a].mean()<.25: continue
        d=math.hypot((x+a/2)/w-.5,(y+b/2)/h-.5)
        shells.append((math.sqrt(area)*math.exp(-3*d),(x,y,a,b)))
    if shells: return max(shells)[1]
    lab = cv.cvtColor(cv.GaussianBlur(frame,(7,7),0),cv.COLOR_BGR2LAB).astype('float32')
    rim = np.vstack((lab[0],lab[-1],lab[:,0],lab[:,-1]))
    contrast = np.linalg.norm(lab-np.median(rim,axis=0),axis=2)
    contrast = np.uint8(np.minimum(contrast,255))
    t,_ = cv.threshold(contrast,0,255,cv.THRESH_OTSU)
    motion = cv.cvtColor(cv.absdiff(frame,later),cv.COLOR_BGR2GRAY)
    masks = [contrast>max(t,15), motion>30]
    options = []
    for i,mask in enumerate(masks):
        if mask.mean()>.65: continue
        m = cv.morphologyEx(np.uint8(mask),cv.MORPH_CLOSE,np.ones((9,9),np.uint8))
        for contour in cv.findContours(m,cv.RETR_EXTERNAL,cv.CHAIN_APPROX_SIMPLE)[0]:
            x,y,a,b = cv.boundingRect(contour)
            if min(a,b)<10 or a*b>.78*w*h or cv.contourArea(contour)<.00025*w*h: continue
            distance = math.hypot((x+a/2)/w-.5,(y+b/2)/h-.5)
            change = masks[1][y:y+b,x:x+a].mean()
            score = math.sqrt(cv.contourArea(contour))*math.exp(-3*distance)*(1+change)
            if i: score *= .45
            if min(x,y,w-x-a,h-y-b)<2: score *= .35
            p = max(3,round(.07*min(a,b)))
            l,r = max(0,x-p),min(w,x+a+p)
            u,d = max(0,y-p),min(h,y+b+p)
            options.append((score,(l,u,r-l,d-u)))
    return max(options)[1] if options else None

def inspect(path):
    cap = read_source(path)
    try:
        ok,raw = cap.read()
        if not ok: raise ValueError("Cannot read the first frame.")
        h,w = raw.shape[:2]
        scale = min(1,840/w,445/h)
        size = round(w*scale),round(h*scale)
        first = cv.resize(raw,size,interpolation=cv.INTER_AREA)
        last = first
        for _ in range(6):
            ok,raw = cap.read()
            if not ok: break
            last = cv.resize(raw,size,interpolation=cv.INTER_AREA)
        return first,(w,h),detect(first,last)
    finally: cap.release()

def crop_size(w,h,poses):
    # Each pose maps centred reference coordinates to source pixel centres.
    # Bound both rotated half-extents, leaving room for cubic interpolation.
    limit=1.
    for a,b,x,y in poses:
        limit=min(limit,2*min(x-2,w-3-x)/(abs(a)*w+abs(b)*h),
                        2*min(y-2,h-3-y)/(abs(b)*w+abs(a)*h))
    g=math.gcd(w,h)
    k=2*math.floor(limit*g/2)
    if k<2: raise ValueError("No border-free crop fits the original aspect ratio. Try a shorter clip or adjust the selection.")
    return w//g*k,h//g*k

def matrix(pose,origin):
    a,b,x,y=pose
    u,v=origin
    return np.array([[a,-b,x-a*u+b*v],[b,a,y-b*u-a*v]])

def locate(ref,current,features,pose,center,diameter):
    initial=cv.transform(features,matrix(pose,center))
    opts=dict(winSize=(21,21),maxLevel=4,
              criteria=(cv.TERM_CRITERIA_EPS|cv.TERM_CRITERIA_COUNT,30,.005))
    q,status,err=cv.calcOpticalFlowPyrLK(ref,current,features,initial,
                            flags=cv.OPTFLOW_USE_INITIAL_FLOW,**opts)
    back,valid,_=cv.calcOpticalFlowPyrLK(current,ref,q,features.copy(),
                            flags=cv.OPTFLOW_USE_INITIAL_FLOW,**opts)
    keep=(status[:,0]>0)&(valid[:,0]>0)&(err[:,0]<36)&(np.linalg.norm((back-features)[:,0],axis=1)<1.5)
    if keep.sum()<5: return None
    p=features[keep,0]-center
    q=q[keep,0]
    M,inliers=cv.estimateAffinePartial2D(p,q,method=cv.RANSAC,
        ransacReprojThreshold=max(1.3,min(3.,diameter*.005)),refineIters=15)
    if M is None or inliers.sum()<max(5,keep.sum()*.45): return None
    chosen=inliers.ravel().astype(bool)
    if np.linalg.norm(p[chosen].std(axis=0))<diameter*.115: return None
    a,b,x,y=M[0,0],M[1,0],M[0,2],M[1,2]
    ratio=complex(a,b)/complex(*pose[:2])
    if not .80<abs(ratio)<1.25 or abs(np.angle(ratio))>.35: return None
    return np.array([a,b,x,y]),q[chosen]

def refine(ref,gray,center,axes,guess):
    # Register only the shell interior, then project the affine fit onto a similarity.
    rx,ry=np.rint(axes).astype(int)
    size=2*rx+1,2*ry+1
    origin=(rx,ry)
    target=cv.getRectSubPix(ref,size,tuple(center))
    sample=cv.warpAffine(gray,matrix(guess,origin),size,flags=cv.INTER_LINEAR|cv.WARP_INVERSE_MAP)
    mask=np.zeros_like(target)
    cv.ellipse(mask,origin,tuple(np.rint(.86*axes).astype(int)),0,0,360,255,-1)
    try:
        score,m=cv.findTransformECC(target,sample,np.eye(2,3,dtype=np.float32),cv.MOTION_AFFINE,
                                     (3,30,1e-6),mask,5)
    except cv.error: return None
    a=(m[0,0]+m[1,1])/2
    b=(m[1,0]-m[0,1])/2
    if score<.78 or not .85<math.hypot(a,b)<1.15 or abs(b)>.28: return None
    if np.linalg.norm(m[:,:2]-[[a,-b],[b,a]])>.065: return None
    z=complex(*guess[:2])*complex(a,b)
    xy=matrix(guess,origin)@np.r_[m@[rx,ry,1],1.]
    return np.array([z.real,z.imag,*xy])

def track(src,size,box,update):
    cap=read_source(src)
    fps=cap.get(cv.CAP_PROP_FPS)
    total=int(cap.get(cv.CAP_PROP_FRAME_COUNT))
    poses=[]
    gaps=0
    try:
        if not 0<fps<1000: raise ValueError("Cannot read the frame rate.")
        while True:
            ok,raw=cap.read()
            if not ok: break
            gray=cv.cvtColor(raw,cv.COLOR_BGR2GRAY)
            if not poses:
                H,W=gray.shape
                factor=np.array(size)/[W,H]
                axes=np.array(box[2:])/factor/2
                center=(np.array(box[:2])+np.array(box[2:])/2)/factor-.5
                diameter=2*min(axes)
                mask=np.zeros_like(gray)
                cv.ellipse(mask,tuple(np.rint(center).astype(int)),tuple(np.rint(.89*axes).astype(int)),0,0,360,255,-1)
                ref=gray
                features=cv.goodFeaturesToTrack(ref,180,.006,max(3,diameter/35),mask=mask,blockSize=5)
                if features is None or len(features)<5:
                    raise ValueError("Too few features on the shell. Include more distinct spots or start with a sharper frame.")
                pose=np.array([1.,0.,*center])
                dots=features[:,0]
            else:
                result=locate(ref,gray,features,pose,center,diameter)
                guess=pose if result is None else result[0]
                refined=refine(ref,gray,center,axes,guess)
                if refined is not None:
                    result=(refined,result[1] if result is not None else [])
                else: result=None
                if result is None:
                    gaps+=1
                    if gaps>3: raise ValueError(f"Tracking lost near frame {len(poses)+1}. Select the shell again or split the clip.")
                    poses.append(None)
                    update(f"Frame {len(poses)}   •   Trying to recover tracking…",65*len(poses)/max(total,len(poses)),None)
                    continue
                new,dots=result
                for j in range(gaps):
                    poses[len(poses)-gaps+j]=pose+(new-pose)*(j+1)/(gaps+1)
                pose=new
                gaps=0
            poses.append(pose)
            n=len(poses)
            if n%4==1:
                pic=cv.resize(raw,size,interpolation=cv.INTER_AREA)
                for point in dots:
                    cv.circle(pic,tuple(np.rint(point*factor).astype(int)),2,(60,255,120),-1)
                mid=tuple(np.rint(pose[2:]*factor).astype(int))
                cv.drawMarker(pic,mid,(255,255,255),cv.MARKER_CROSS,16,2)
                update(f"Tracking frame {n} / {total or '?'}    •    {len(dots)} feature points",n/max(total,n)*65,pic)
        if gaps: raise ValueError("Tracking lost at the end. Trim the last few frames and try again.")
        if not poses or total>len(poses)+1: raise ValueError("Could not decode the entire video.")
        return np.array(poses),fps,W,H
    finally: cap.release()

def export(src,dst,points,fps,w,h,update):
    cap = read_source(src)
    try:
        with tempfile.TemporaryDirectory(dir=dst.parent) as tmp:
            out = Path(tmp)/'render.mp4'
            cmd=[imageio_ffmpeg.get_ffmpeg_exe(),'-loglevel','error','-f','rawvideo',
                 '-pix_fmt','bgr24','-s',f'{w}x{h}','-r',str(fps),'-i','pipe:0',
                 '-i',str(src),'-map','0:v:0','-map','1:a:0?','-c:v','libx264',
                 '-pix_fmt','yuv420p','-crf','17','-preset','fast','-c:a','aac',
                 '-b:a','192k','-movflags','+faststart',str(out)]
            with tempfile.TemporaryFile() as log:
                proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stderr=log)
                try:
                    for i,pose in enumerate(points):
                        ok,f = cap.read()
                        if not ok: raise ValueError("Could not read a frame during export.")
                        M=matrix(pose,((w-1)/2,(h-1)/2))
                        cut=cv.warpAffine(f,M,(w,h),flags=cv.INTER_CUBIC|cv.WARP_INVERSE_MAP)
                        proc.stdin.write(cut.tobytes())
                        if i%5==0: update(f"Exporting frame {i+1} / {len(points)}",65+35*(i+1)/len(points),None)
                    proc.stdin.close()
                    if proc.wait(): raise BrokenPipeError
                except BrokenPipeError:
                    proc.wait()
                    log.seek(0)
                    raise RuntimeError(log.read().decode(errors='replace')[-600:] or 'FFmpeg failed')
                finally:
                    if proc.poll() is None: proc.kill()
                    proc.wait()
            check=read_source(out)
            try:
                if not check.read()[0] or int(check.get(cv.CAP_PROP_FRAME_COUNT))!=len(points):
                    raise ValueError("Could not verify the exported video.")
            finally: check.release()
            os.replace(out,dst)
    finally: cap.release()

class Window:
    def __init__(self,root):
        self.root=root
        root.title('Focus Macro 2.0  |  Locked Mode')
        root.configure(bg='#142032')
        self.busy=False
        self.src=None
        self.start=None
        self.events=queue.Queue()
        self.stop=threading.Event()
        bar=tk.Frame(root,bg='#142032')
        bar.pack(fill='x',padx=16,pady=12)
        tk.Label(bar,text='FOCUS   /   Macro Lock',bg='#142032',fg='#63efd0',font=('Segoe UI',14,'bold')).pack(side='left')
        self.buttons=[]
        for label,fn in [('Open MP4',self.open),('Auto Select',self.auto),('Analyze and Export',self.run),('Stop',self.cancel)]:
            btn=ttk.Button(bar,text=label,command=fn)
            btn.pack(side='left',padx=6)
            self.buttons.append(btn)
        self.canvas=tk.Canvas(root,width=840,height=445,bg='#080f18',highlightthickness=0)
        self.canvas.pack(padx=16)
        self.canvas.create_text(420,220,text='Open an MP4, then check the green box or drag to select the shell.',fill='#c7d5ea',font=('Segoe UI',14))
        self.canvas.bind('<Button-1>',self.press)
        self.canvas.bind('<B1-Motion>',self.drag)
        self.canvas.bind('<ButtonRelease-1>',self.release)
        self.info=tk.StringVar(value='Local processing   •   Original aspect ratio   •   H.264 MP4')
        tk.Label(root,textvariable=self.info,bg='#142032',fg='white',font=('Segoe UI',11),wraplength=820).pack(pady=8)
        self.progress=ttk.Progressbar(root,length=840)
        self.progress.pack(pady=(0,12))
        self.lock(False)
        root.protocol('WM_DELETE_WINDOW',self.close)
        root.after(60,self.poll)

    def lock(self,busy):
        self.busy=busy
        for i,b in enumerate(self.buttons):
            enabled=busy if i==3 else not busy and (i==0 or self.src is not None)
            b.config(state='normal' if enabled else 'disabled')

    def show(self,f):
        self.img=tk.PhotoImage(data=cv.imencode('.png',f)[1].tobytes(),format='png')
        self.canvas.delete('all')
        self.canvas.create_image(self.dx,self.dy,image=self.img,anchor='nw')

    def open(self):
        name=filedialog.askopenfilename(title="Open original video",filetypes=[('MP4','*.mp4'),('All','*')])
        if not name: return
        try: self.first,self.wh,self.suggest=inspect(name)
        except Exception as e: return messagebox.showerror('Could not open video',str(e))
        self.src=Path(name)
        h,w=self.first.shape[:2]
        self.dx,self.dy=(840-w)//2,(445-h)//2
        self.progress['value']=0
        self.lock(False)
        self.auto()

    def auto(self):
        self.box=self.suggest
        self.reset()

    def reset(self):
        self.show(self.first)
        if self.box: self.draw(self.box)
        self.info.set(f'Original {self.wh[0]} × {self.wh[1]} px    |    '+('Keep spots inside the oval and legs outside. Drag to adjust.' if self.box else 'No subject detected. Drag a box around the shell.'))

    def draw(self,box):
        x,y,a,b=box
        x+=self.dx
        y+=self.dy
        self.canvas.delete('box')
        self.canvas.create_rectangle(x,y,x+a,y+b,outline='#48ff9f',width=2,tags='box')
        self.canvas.create_oval(x+.055*a,y+.055*b,x+.945*a,y+.945*b,outline='#ffd47a',tags='box')
        x+=a/2
        y+=b/2
        for coords in [(x-7,y,x+7,y),(x,y-7,x,y+7)]:
            self.canvas.create_line(*coords,fill='#48ff9f',width=2,tags='box')

    def point(self,e):
        h,w=self.first.shape[:2]
        return min(w,max(0,e.x-self.dx)),min(h,max(0,e.y-self.dy))

    def press(self,e):
        if self.src and not self.busy: self.start=self.point(e)

    def drag(self,e):
        if self.start is None or self.busy: return
        x,y=self.start
        u,v=self.point(e)
        box=min(x,u),min(y,v),abs(x-u),abs(y-v)
        self.draw(box)
        return box

    def release(self,e):
        box=self.drag(e)
        self.start=None
        if box:
            if min(box[2:])>=10: self.box=box
            self.reset()

    def update(self,msg,pct,pic):
        if self.stop.is_set(): raise InterruptedError
        self.events.put(('progress',(msg,pct,pic)))

    def worker(self,fn):
        try:
            value=fn()
            self.events.put(('done',value))
        except InterruptedError: self.events.put(('cancel',None))
        except Exception as e: self.events.put(('error',str(e)))

    def run(self):
        if not self.box: return messagebox.showinfo('Select a subject','Drag a box around the shell first.')
        self.stop.clear()
        self.lock(True)
        self.info.set('Analyzing motion…')
        threading.Thread(target=self.worker,args=(lambda:track(self.src,self.first.shape[1::-1],self.box,self.update),)).start()

    def cancel(self):
        self.stop.set()
        self.info.set('Stopping…')

    def close(self):
        if self.busy: self.cancel()
        else: self.root.destroy()

    def confirm(self,result):
        points,fps,W,H=result
        w,h=crop_size(W,H,points)
        self.summary=f'Original {W} × {H} px   →   Output {w} × {h} px   |   {100*w*h/W/H:.1f}% of pixels retained'
        self.info.set(self.summary)
        question=self.summary+'\n\nPosition, rotation and scale will stay locked. The crop size is fixed throughout.'
        if w<self.box[2]*W/self.first.shape[1] or h<self.box[3]*H/self.first.shape[0]:
            question+='\nWarning! The crop is smaller than your selection and may cut off part of the subject.'
        if not messagebox.askokcancel('Confirm crop',question+'\nSave the stabilized MP4?'): return False
        name=filedialog.asksaveasfilename(title="Save stabilized video",initialdir=str(self.src.parent),initialfile=self.src.stem+'_macro_A.mp4',defaultextension='.mp4',filetypes=[('MP4','*.mp4')],confirmoverwrite=True)
        if not name: return False
        dst=Path(name)
        if dst.suffix.lower()!='.mp4' or dst.resolve()==self.src.resolve():
            raise ValueError('Choose a different .mp4 filename to keep the original video.')
        self.dst=dst
        threading.Thread(target=self.worker,args=(lambda:export(self.src,dst,points,fps,w,h,self.update),)).start()
        return True

    def poll(self):
        try:
            while not self.events.empty():
                kind,val=self.events.get()
                if kind=='progress':
                    msg,pct,pic=val
                    self.info.set(msg)
                    self.progress['value']=pct
                    if pic is not None: self.show(pic)
                    continue
                if kind=='error': raise RuntimeError(val)
                if kind=='done' and val is None:
                    self.reset()
                    self.progress['value']=100
                    self.info.set(self.summary)
                    messagebox.showinfo('Export complete',self.summary+'\n\n'+str(self.dst))
                elif kind=='done' and not self.stop.is_set() and self.confirm(val): continue
                else:
                    self.reset()
                    self.progress['value']=0
                self.lock(False)
        except Exception as e:
            self.lock(False)
            self.reset()
            messagebox.showerror('Processing failed',str(e))
        self.root.after(60,self.poll)

if __name__=='__main__':
    root=tk.Tk()
    Window(root)
    root.mainloop()
