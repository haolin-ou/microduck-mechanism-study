"""Interactive keyboard viewer for the new physical reference robot."""
import math
import time
from pathlib import Path
import glfw
import mujoco
import numpy as np
from PIL import Image


def run(sim,max_frames=None,screenshot=None):
    if not glfw.init():raise RuntimeError('Unable to initialize the graphical display')
    window=None;context=None
    try:
        glfw.window_hint(glfw.SAMPLES,4)
        window=glfw.create_window(1280,850,'Mechanical V2 - New Joint Layout',None,None)
        if window is None:raise RuntimeError('Unable to create the simulator window')
        glfw.make_context_current(window);glfw.swap_interval(1)
        camera=mujoco.MjvCamera();camera.type=mujoco.mjtCamera.mjCAMERA_FREE
        camera.distance=.68;camera.azimuth=145;camera.elevation=-14;camera.lookat[:]=[0,0,.16]
        option=mujoco.MjvOption();option.geomgroup[3]=0;option.sitegroup[:]=0
        scene=mujoco.MjvScene(sim.model,maxgeom=max(10000,sim.model.ngeom+1000))
        context=mujoco.MjrContext(sim.model,mujoco.mjtFontScale.mjFONTSCALE_150)
        state={'paused':False,'focused':bool(glfw.get_window_attrib(window,glfw.FOCUSED)),'drag':False,'cursor':glfw.get_cursor_pos(window),'error':''}
        def key_callback(win,key,scan,action,mods):
            if action!=glfw.PRESS or not state['focused']:return
            try:
                if key==glfw.KEY_ESCAPE:glfw.set_window_should_close(win,True)
                elif key==glfw.KEY_P:state['paused']=not state['paused']
                elif key==glfw.KEY_R:sim.reset();state['error']='';state['paused']=False
                elif key==glfw.KEY_T:sim.trigger_roll()
                elif key==glfw.KEY_F:sim.toggle_fold()
                elif key==glfw.KEY_C:option.geomgroup[1]=1-int(option.geomgroup[1])
                elif key==glfw.KEY_X:option.geomgroup[3]=1-int(option.geomgroup[3])
                elif key==glfw.KEY_HOME:camera.distance=.68;camera.azimuth=145;camera.elevation=-14
            except Exception as error:state['error']=str(error);state['paused']=True
        def focus_callback(win,value):state['focused']=bool(value);state['drag']=False
        def mouse_callback(win,button,action,mods):
            if button==glfw.MOUSE_BUTTON_LEFT:state['drag']=action==glfw.PRESS;state['cursor']=glfw.get_cursor_pos(win)
        def cursor_callback(win,x,y):
            oldx,oldy=state['cursor'];state['cursor']=(x,y)
            if state['drag'] and state['focused']:
                camera.azimuth=(camera.azimuth-(x-oldx)*.3)%360
                camera.elevation=float(np.clip(camera.elevation-(y-oldy)*.3,-85,15))
        def scroll_callback(win,x,y):camera.distance=float(np.clip(camera.distance*math.exp(-.12*y),.24,4))
        glfw.set_key_callback(window,key_callback);glfw.set_window_focus_callback(window,focus_callback)
        glfw.set_mouse_button_callback(window,mouse_callback);glfw.set_cursor_pos_callback(window,cursor_callback);glfw.set_scroll_callback(window,scroll_callback)
        previous=time.perf_counter();accumulator=0.;frames=0
        while not glfw.window_should_close(window):
            frame_start=time.perf_counter();elapsed=min(frame_start-previous,.1);previous=frame_start
            glfw.poll_events()
            focused=state['focused'];command=np.zeros(3)
            if focused and not state['paused']:
                down=lambda key:glfw.get_key(window,key)==glfw.PRESS
                command[0]=.4*(int(down(glfw.KEY_W) or down(glfw.KEY_UP))-int(down(glfw.KEY_S) or down(glfw.KEY_DOWN)))
                command[2]=.7*(int(down(glfw.KEY_A) or down(glfw.KEY_LEFT))-int(down(glfw.KEY_D) or down(glfw.KEY_RIGHT)))
                if down(glfw.KEY_SPACE):command[:]=0
                accumulator=min(accumulator+elapsed,.1)
                while accumulator>=sim.control_dt:
                    try:sim.step(command)
                    except Exception as error:state['error']=str(error);state['paused']=True;break
                    accumulator-=sim.control_dt
            else:accumulator=0
            target=sim.data.qpos[:3].copy();target[2]=max(.11,target[2]+.025)
            camera.lookat[:]+=(target-camera.lookat)*(1-math.exp(-8*elapsed))
            width,height=glfw.get_framebuffer_size(window)
            if width<1 or height<1:time.sleep(.02);continue
            viewport=mujoco.MjrRect(0,0,width,height)
            mujoco.mjv_updateScene(sim.model,sim.data,option,None,camera,mujoco.mjtCatBit.mjCAT_ALL,scene)
            mujoco.mjr_render(viewport,scene,context)
            mode=getattr(sim,'mode','stand').upper()
            status='PAUSED' if state['paused'] else ('CLICK WINDOW TO CONTINUE' if not focused else mode)
            title=f'MECHANICAL V2 / NEW LINKS AND JOINT LOCATIONS\n{status}\nMass {sim.model.body_mass.sum()*1000:.0f} g | 14 driven joints / 15 servo CAD | Time {sim.data.time:.1f} s'
            if state['error']:title+='\nERROR: '+state['error'][:110]
            if sim.uprightness()<.4 and mode!='ROLL':title+='\nLOW / FALLEN - R resets the experiment'
            helptext='W / S: walk | A / D: turn | Release / Space: stop\nF: fold / unfold | T: roll trial (NOT PASSED) | R: reset\nC: shell on/off | P: pause | X: collisions | Home: view\nMouse drag: orbit | Scroll: zoom | Esc: exit\n54 / 52 mm legs | 28 mm short neck | mass estimate\nExperimental CAD; original policy transfer under test'
            mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL,mujoco.mjtGridPos.mjGRID_TOPLEFT,viewport,title,'',context)
            mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL,mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,viewport,helptext,'',context)
            frames+=1
            done=max_frames is not None and frames>=max_frames
            if done and screenshot:
                path=Path(screenshot);path.parent.mkdir(parents=True,exist_ok=True)
                pixels=np.empty((height,width,3),dtype=np.uint8);mujoco.mjr_readPixels(pixels,None,viewport,context)
                Image.fromarray(np.flipud(pixels)).save(path)
            glfw.swap_buffers(window)
            if done:break
            rest=1/60-(time.perf_counter()-frame_start)
            if rest>0:time.sleep(rest)
        return frames
    finally:
        if context is not None:context.free()
        if window is not None:glfw.destroy_window(window)
        glfw.terminate()
