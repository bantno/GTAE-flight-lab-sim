# README media

The animations in the main README are recorded from YJFL's own GUI widgets,
rendered off-screen with no hardware attached.

| File | Script |
|---|---|
| `pitch-damping-compare.gif` | `tools/media/pitch_damping_compare.py` |
| `derivative-edit.gif` | `tools/media/derivative_edit.py` (also needs Pillow) |

To regenerate one, run its script into an empty frames folder from the
repository root, then encode the frames with ffmpeg's two-pass palette method:

```bat
python tools\media\pitch_damping_compare.py . frames
ffmpeg -framerate 30 -i frames\f%04d.png -vf "fps=15,scale=1100:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle" -loop 0 docs\media\pitch-damping-compare.gif
```

```bat
python tools\media\derivative_edit.py . frames
ffmpeg -framerate 24 -i frames\f%04d.png -vf "fps=12,scale=800:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle" -loop 0 docs\media\derivative-edit.gif
```

`pitch_damping_compare.py` takes an optional third argument, the factor
applied to `Cm_q` (default 0.5).
