import argparse, json
from pathlib import Path
import cv2 as cv
import numpy as np
SIZE=(1280,720); PATTERN=(7,7)

def corners(im):
    return cv.findChessboardCornersSB(cv.cvtColor(im,cv.COLOR_BGR2GRAY),PATTERN,flags=cv.CALIB_CB_NORMALIZE_IMAGE)

def capture(folder,index):
    folder.mkdir(parents=True,exist_ok=True)
    cap=cv.VideoCapture(index)
    try:
        if not cap.isOpened(): raise RuntimeError('Camera unavailable')
        for prop,val in [(cv.CAP_PROP_FOURCC,cv.VideoWriter_fourcc(*'MJPG')),(cv.CAP_PROP_FRAME_WIDTH,1280),(cv.CAP_PROP_FRAME_HEIGHT,720),(cv.CAP_PROP_FPS,30)]: cap.set(prop,val)
        n=0
        while True:
            ok,im=cap.read()
            if not ok: raise RuntimeError('Frame unavailable')
            if im.shape[1::-1]!=SIZE: raise RuntimeError('Wrong resolution')
            found,c=corners(im); view=im.copy()
            if found: cv.drawChessboardCorners(view,PATTERN,c,found)
            cv.putText(view,f'C: save | Q: quit | saved {n}',(15,30),cv.FONT_HERSHEY_SIMPLEX,.7,(0,255,0),2)
            cv.imshow('Calibration capture',view); key=cv.waitKey(1)&255
            if key in (ord('q'), ord('Q')): break
            if key in (ord('c'), ord('C')):
                i=0
                while (folder/f'checkerboard_{i:03d}.png').exists(): i+=1
                if not cv.imwrite(str(folder/f'checkerboard_{i:03d}.png'),im): raise RuntimeError('Save failed')
                n+=1
    finally: cap.release(); cv.destroyAllWindows()

def fit(model,O,I):
    if model=='fisheye':
        return cv.fisheye.calibrate([o.reshape(1,-1,3).astype('float64') for o in O],[i.reshape(1,-1,2).astype('float64') for i in I],SIZE,np.eye(3),np.zeros((4,1)),flags=cv.fisheye.CALIB_RECOMPUTE_EXTRINSIC|cv.fisheye.CALIB_CHECK_COND|cv.fisheye.CALIB_FIX_SKEW)
    return cv.calibrateCamera(O,I,SIZE,None,None,flags=cv.CALIB_RATIONAL_MODEL if model=='rational' else 0)

def project(model,o,r,t,K,D):
    if model=='fisheye': return cv.fisheye.projectPoints(o.reshape(1,-1,3).astype('float64'),r,t,K,D)[0].reshape(-1,2)
    return cv.projectPoints(o,r,t,K,D)[0].reshape(-1,2)

def validate(model,O,I,K,D):
    errors=[]
    for o,i in zip(O,I):
        if model=='fisheye':
            pts=cv.fisheye.undistortPoints(i.astype('float64'),K,D); k=np.eye(3); d=None
        else: pts=i; k=K; d=D
        ok,r,t=cv.solvePnP(o,pts,k,d)
        if not ok: raise RuntimeError('Validation pose failed')
        e=project(model,o,r,t,K,D)-i.reshape(-1,2); errors.extend(np.sum(e*e,axis=1))
    return float(np.sqrt(np.mean(errors)))

def calibrate(folder,square,out):
    if square<=0: raise ValueError('Square size must be positive')
    obj=np.zeros((49,3),np.float32); obj[:,:2]=np.mgrid[0:7,0:7].T.reshape(-1,2)*square
    O=[]; I=[]
    for p in sorted(folder.glob('*.png')):
        im=cv.imread(str(p))
        if im is None or im.shape[1::-1]!=SIZE: print('Skipped:',p); continue
        found,c=corners(im)
        if found: O.append(obj.copy()); I.append(c)
        else: print('No corners:',p)
    if len(O)<20: raise RuntimeError('Need at least 20 valid images; 30–40 recommended')
    idx=np.random.default_rng(42).permutation(len(O)); n=max(4,len(O)//5); test=idx[:n]; train=idx[n:]
    out.mkdir(parents=True,exist_ok=True)
    for model in ('brown','rational','fisheye'):
        try:
            rms,K,D,_,_=fit(model,[O[j] for j in train],[I[j] for j in train]); val=validate(model,[O[j] for j in test],[I[j] for j in test],K,D)
            rms_all,K,D,_,_=fit(model,O,I)
            if not np.isfinite(K).all() or not np.isfinite(D).all() or not np.isfinite(val): raise RuntimeError('Nonfinite result')
            data=dict(camera_model='opencv_fisheye' if model=='fisheye' else 'opencv_pinhole',distortion_model=model,image_width=1280,image_height=720,camera_matrix=K.tolist(),dist_coeffs=D.ravel().tolist(),training_rms_px=float(rms),validation_rms_px=val,rms_reprojection_error_px=float(rms_all),square_size_mm=square,checkerboard_pattern=list(PATTERN),number_of_images=len(O))
            (out/f'intrinsics_{model}.json').write_text(json.dumps(data,indent=2))
            print(f'\n{model}: train {rms:.3f}, validation {val:.3f}, all {rms_all:.3f} px\nK={K}\nD={D.ravel()}')
        except (cv.error,RuntimeError) as e: print(model,'failed:',e)

if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('mode',nargs='?',default='calibrate',choices=['capture','calibrate']); p.add_argument('--folder',type=Path,default=Path('checkerboard')); p.add_argument('--camera',type=int,default=0); p.add_argument('--square-mm',type=float); p.add_argument('--output',type=Path,default=Path('intrinsics')); a=p.parse_args()
    if a.mode=='capture': capture(a.folder,a.camera)
    elif a.square_mm is None: p.error('Supply measured --square-mm')
    else: calibrate(a.folder,a.square_mm,a.output)
