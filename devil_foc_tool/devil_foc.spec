from pathlib import Path

root = Path(SPECPATH)
# pyqtgraph can discover optional integrations from the build environment.
excluded = ['scipy', 'matplotlib', 'h5py', 'numba', 'IPython', 'pytest',
            'pandas', 'sphinx', 'tkinter', 'PyQt6', 'PySide2', 'PySide6']
gui = Analysis([str(root / 'main.py')], pathex=[str(root)], excludes=excluded)
cli = Analysis(
    [str(root / 'devil_cli.py')], pathex=[str(root)],
    datas=[(str(root / 'profiles'), 'profiles')], excludes=excluded,
)

gui_exe = EXE(PYZ(gui.pure), gui.scripts, [], exclude_binaries=True,
              name='DevilFOC', console=False, upx=False)
cli_exe = EXE(PYZ(cli.pure), cli.scripts, [], exclude_binaries=True,
              name='devil_cli', console=True, upx=False)

COLLECT(gui_exe, cli_exe, gui.binaries, cli.binaries, gui.datas, cli.datas,
        name='DevilFOC', upx=False)
