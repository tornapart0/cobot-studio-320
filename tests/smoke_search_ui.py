"""Optional desktop test using the installed simulator runtime.

Requires the installed app to contain current code and MuJoCo support.
Exercises actual UI entry points. No physical camera or serial device opens.
"""
import time
from pathlib import Path
import tkinter as tk
from cobot_studio.app import App
root=tk.Tk()
app=App(root)
app.camera.root=Path.home()/'Library/Application Support/Cobot Studio/app'
app.start_tabletop()
def until(predicate,seconds=30):
 deadline=time.monotonic()+seconds
 while time.monotonic()<deadline:
  root.update()
  if predicate():return
  time.sleep(.03)
 raise AssertionError((app.search_status.get(),app.camera.error,app.search_session.status if app.search_session else None))
try:
 until(lambda:app.pointing.ready)
 assert app.camera.simulation and app.controller.robot is None and not app.robot_output.get()
 app.start_search()
 assert app.search_session is not None
 until(lambda:app.search_session.state in ('choose','stopped','not_found'))
 assert app.search_session.state=='choose',app.search_session.status
 until(lambda:app.search_objects.size()>0)
 index=next(i for i,item in enumerate(app.search_session.candidates) if item['label']=='blue target')
 app.search_objects.selection_set(index)
 app.confirm_search()
 until(lambda:app.search_session.state in ('aligned','stopped','not_found'))
 assert app.search_session.state=='aligned',app.search_session.status
 assert app.controller.robot is None and not app.robot_output.get()
 print('Desktop simulator workflow passed: scripted point, off-screen search, candidate selection, centering. No real camera/serial opened.')
finally:
 app.stop()
 app.stop_camera()
 root.destroy()
