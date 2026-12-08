"""Interactive English parameter panels, with an explicitly static historical image.

This mode never loads a policy, integrates physics or claims a new model result.
The panels and JSON validation/save logic are the same as in the real editor.
"""
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, ttk
from PIL import Image, ImageTk

import editor

NOTICE = 'INTERFACE PREVIEW  |  Static historical model image — no live simulation'

def fit_english_layout(app):
    """Allow room for English labels without changing archived UI source."""
    app.root.geometry('1600x960')
    app.root.minsize(1450, 850)
    panel = app.notebook.master
    panel.configure(width=620)
    panel.master.grid_columnconfigure(1, minsize=620)
    ttk.Style(app.root).configure('TNotebook.Tab', padding=(7, 9))

class PreviewSession:
    def __init__(self, *args):
        self.sim = None
    def close(self):
        pass

class PreviewApp(editor.EditorApp):
    def __init__(self, root, project, **kwargs):
        original_session = editor.EditorSession
        editor.EditorSession = PreviewSession
        try:
            super().__init__(root, project, Path(project) / 'model_editor' / 'work', start_loop=False, **kwargs)
        finally:
            editor.EditorSession = original_session
        root.title('Microduck | English parameter interface preview')
        fit_english_layout(self)
        self.overall_info.set('Live dimensions and mass are unavailable.\nSet target values below; save a JSON preset for the full runtime.')
        self.shell_dimensions.set('Shell dimensions require the full runtime.')
        self.grasp_panel.set_status('Parameter editing only. Grasping and walking are disabled in preview mode.')
        self.apply_button.configure(text='Validate Parameters')
        self.walk_button.configure(state='disabled')
        for button in self.grasp_panel.buttons.values():
            button.configure(state='disabled')
        for button in self.shell_panel.buttons.values():
            button.configure(state='disabled')
        disabled = {'Stand', 'Reset', 'Reset View', 'Export Scene', 'Show Colliders', 'Show Joints', 'Show COM', 'Shell: on / off', 'Pause'}
        def configure_preview_controls(widget):
            if isinstance(widget, (ttk.Button, tk.Button, ttk.Checkbutton)) and str(widget.cget('text')) in disabled:
                widget.configure(state='disabled')
            if isinstance(widget, (tk.Label, ttk.Label)):
                label = str(widget.cget('text'))
                if label == '3D Preview':
                    widget.configure(text='Historical Model Image')
                elif label.startswith('Drag to rotate'):
                    widget.configure(text='Static reference')
                elif label.startswith('Adjust structure and physics'):
                    widget.configure(text='Explore Microduck parameters and save a preset.')
                elif label.startswith('Review the static preview'):
                    widget.configure(text='Validate your settings, then save a JSON preset for the complete runtime.')
            if isinstance(widget, ttk.Combobox) and str(widget.cget('textvariable')) == str(self.mode):
                widget.configure(width=17)
            for child in widget.winfo_children():
                configure_preview_controls(child)
        configure_preview_controls(root)
        for binding in ('<ButtonPress-1>', '<B1-Motion>', '<ButtonRelease-1>', '<MouseWheel>'):
            self.viewport.unbind(binding)
        self.viewport.bind('<Configure>', lambda event: self._draw_reference())
        # Crop only the robot viewport from the preserved source screenshot.
        # This is never presented as a new model render or a simulation result.
        with Image.open(Path(project) / 'gallery' / 'editor-layout.png') as original:
            self._reference = original.crop((103, 158, 895, 686)).copy()
        self.root.after_idle(self._draw_reference)

    def _draw_reference(self):
        if not hasattr(self, '_reference'):
            return
        picture = self._reference.copy()
        picture.thumbnail((max(50, self.viewport.winfo_width()), max(50, self.viewport.winfo_height())), Image.Resampling.LANCZOS)
        self._photo = ImageTk.PhotoImage(picture, master=self.root)
        self.viewport.configure(image=self._photo)

    def apply(self):
        try:
            values = self.collect()
            colors = self.appearance_panel.get_colors()
            parts = self.parts_panel.get_parts()
            servos = self.servo_panel.get_servos()
            grasp = self.grasp_panel.get_settings()
        except (ValueError, tk.TclError) as exc:
            messagebox.showerror('Invalid parameters', str(exc), parent=self.root)
            return False
        self.session.values, self.session.colors = values, colors
        self.session.parts, self.session.servos, self.session.grasp = parts, servos, grasp
        self.dirty = False
        self.pending.set('Parameters valid · model image remains unchanged')
        self.pending_label.configure(fg='#1b806c')
        self.state.set(NOTICE)
        self.detail.set('Edit and save presets. Model, mass, COM and motion are not recomputed in this preview.')
        return True

    def pause(self):
        self.running = self.walking = False
        self.state.set(NOTICE)

    def start_walking(self):
        self.pause()
    stand = start_walking
    reset = start_walking
    reset_camera = start_walking
    export_scene = start_walking

    def grasp_action(self, action):
        self.pause()
        return False

    def shell_action(self, action):
        self.pause()
        return False

    def shell_view_changed(self, *args):
        self.pause()
