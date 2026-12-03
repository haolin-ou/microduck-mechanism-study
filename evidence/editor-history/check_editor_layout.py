"""Capture this application's own window during a visible developer smoke check."""
import json
from pathlib import Path
import sys
import tkinter as tk

from PIL import ImageGrab

sys.path.insert(0, 'D:/Microduck/model_editor')
from editor import EditorApp

output = Path(__file__).parent
root = tk.Tk()
app = EditorApp(root, Path('D:/Microduck'), Path('D:/Microduck/model_editor/work'))
app.appearance_panel.set_colors({'head': '#33B9B0', 'torso': '#5265E5', 'mouth': '#F7AD43'})
app.parts_panel.add_wings()
app.parts_panel.add_shell()
app.apply()
app.notebook.select(3)

def check():
    try:
        root.update_idletasks()
        bounds = (root.winfo_rootx(), root.winfo_rooty(), root.winfo_width(), root.winfo_height())
        data = {'window': bounds, 'screen': (root.winfo_screenwidth(), root.winfo_screenheight()),
                'viewport': (app.viewport.winfo_width(), app.viewport.winfo_height()),
                'apply_button': (app.apply_button.winfo_rootx(), app.apply_button.winfo_rooty(), app.apply_button.winfo_width(), app.apply_button.winfo_height()),
                'render_std': float(app.render_frame().std())}
        data['parts'] = app.session.parts
        data['mass_grams'] = float(app.session.sim.model.body_mass.sum() * 1000)
        (output / 'editor-parts-layout.json').write_text(json.dumps(data, indent=2), encoding='utf-8')
        x, y, w, h = bounds
        ImageGrab.grab(bbox=(x, y, x+w, y+h), all_screens=True).save(output / 'editor-parts-layout.png')
        app._scroll_panels[3].yview_moveto(1)
        root.update()
        ImageGrab.grab(bbox=(x, y, x+w, y+h), all_screens=True).save(output / 'editor-parts-physics-layout.png')
    except Exception as exc:
        (output / 'editor-parts-layout-error.txt').write_text(repr(exc), encoding='utf-8')
    finally:
        app.close()

root.after(1500, check)
root.mainloop()
