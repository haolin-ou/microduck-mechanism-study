import contextlib,io,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import tkinter as tk
from editor import EditorApp
import model

class GraspEditorTests(unittest.TestCase):
    def test_actions_save_reload_and_reset_in_real_editor(self):
        with tempfile.TemporaryDirectory() as work:
            root=tk.Tk();root.withdraw()
            with contextlib.redirect_stdout(io.StringIO()):app=EditorApp(root,Path('D:/Microduck'),Path(work),start_loop=False)
            try:
                self.assertTrue(hasattr(app,'grasp_panel'),'Grasp tab missing')
                panel=app.grasp_panel;panel.enabled.set(True)
                with contextlib.redirect_stdout(io.StringIO()):self.assertTrue(app.apply())
                panel.buttons['pickup'].invoke()
                for _ in range(350):app.advance(.02)
                self.assertTrue(app.session.sim.grasp.held)
                panel.fields['yaw_deg'].set('15.25');self.assertFalse(app.dirty)
                panel.buttons['manual'].invoke()
                for _ in range(150):app.advance(.02)
                self.assertAlmostEqual(app.session.sim.grasp.settings['yaw_deg'],15.25)
                panel.buttons['walk'].invoke();self.assertTrue(app.walking)
                for _ in range(100):app.advance(.02)
                self.assertTrue(app.running)
                self.assertTrue(app.session.sim.grasp.held)
                panel.buttons['release'].invoke();self.assertFalse(app.session.sim.grasp.held)
                self.assertFalse(app.walking)
                p=Path(work)/'夹持.json'
                with patch('editor.filedialog.asksaveasfilename',return_value=str(p)):app.save()
                self.assertTrue(model.load_editor_configuration(p)[4]['enabled'])
                with contextlib.redirect_stdout(io.StringIO()):app.restore_defaults()
                self.assertFalse(app.session.grasp['enabled'])
                with patch('editor.filedialog.askopenfilename',return_value=str(p)),contextlib.redirect_stdout(io.StringIO()):app.load()
                self.assertEqual(app.grasp_panel.get_settings()['yaw_deg'],15.25)
                self.assertFalse(app.session.sim.grasp.held)
                self.assertGreater(app.render_frame().std(),10.)
                app.reset();self.assertEqual(app.session.sim.grasp.mode,'idle')
            finally:app.close()

if __name__=='__main__':unittest.main(verbosity=2)
