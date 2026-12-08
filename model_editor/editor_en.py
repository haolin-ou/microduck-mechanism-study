"""English entry point for the preserved Microduck editor."""
import argparse
from pathlib import Path
import tkinter as tk
from tkinter import messagebox
from english_locale import install

def main():
    install()
    import editor
    from english_preview import PreviewApp, fit_english_layout
    parser = argparse.ArgumentParser(description='Microduck English model editor')
    parser.add_argument('--preview', action='store_true', help='Open real parameter panels with a static historical reference image; no physics')
    parser.add_argument('--project', type=Path, default=Path(__file__).resolve().parent.parent, help='Complete external Microduck runtime for live simulation')
    parser.add_argument('--work', type=Path)
    parser.add_argument('--preset', type=Path)
    parser.add_argument('--posture', choices=('tempo', 'walk'), default='tempo')
    args = parser.parse_args()
    root = tk.Tk()
    try:
        values, colors, parts, servos, grasp = editor.load_editor_configuration(args.preset) if args.preset else (None,) * 5
        initial = dict(initial_values=values, initial_colors=colors, initial_parts=parts, initial_servos=servos, initial_grasp=grasp, posture=args.posture)
        if args.preview:
            # The reference gallery belongs to this publication, not --project.
            app = PreviewApp(root, Path(__file__).resolve().parent.parent, **initial)
        else:
            app = editor.EditorApp(root, args.project, args.work or args.project / 'model_editor' / 'work', **initial)
            fit_english_layout(app)
    except Exception as exc:
        root.withdraw()
        messagebox.showerror('Unable to start Microduck editor', str(exc) + '\n\nUse --preview to inspect parameter controls without the external simulation runtime.', parent=root)
        root.destroy()
        return 1
    root.mainloop()
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
