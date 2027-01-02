# Superb Input Precision

Makes your clicks count at the moment you actually clicked, instead of at the start of the tick.

This is a modified version of [chizz's Superb Input Precision](https://github.com/ch-zzzy/Superb-Input-Precision).

## How is it different from CBF and CBS?

There are two steps to this:

1. Work out **when** you clicked.
2. **Do something** with that info.

SIP, syzzi's Click Between Frames, and RobTop's Click Between Steps all do the first step in pretty much the same way. The second step is where they differ:

- **CBF and CBS** split the tick into smaller ones, which slightly changes the physics.
- **SIP** runs one normal tick, then corrects your position and velocity to match when you clicked.

This avoids the small position errors that splitting a tick can cause.

For the full explanation, see the [GitHub README](https://github.com/infinitekill/Superb-Input-Precision).

## Is it better than CBF?

Not strictly—it is a tradeoff. Both mods use timestamps to achieve instant inputs.

CBF runs real physics at subticks, so it naturally follows the engine's collision and effect behavior. However, splitting the tick changes small physics results and can cause frame shifting.

SIP instead keeps one normal tick, predicts what should happen at the click time, and corrects the result. This avoids the extra rounding and mid-tick updates caused by tick splitting. Its weakness is that prediction has to reproduce every collision and effect correctly; unusual cases can be less accurate than CBF.

Because SIP does not split the tick, X position is still rounded once per tick just like vanilla instead of getting extra rounding from the click position. In extremely tight levels, especially one-frame timings, this keeps the effective timing windows more consistent from attempt to attempt than tick splitting, whose rounding can vary depending on when the click lands.

So, CBF is the better choice if you value running the real engine at subticks, while SIP is the better choice if you want precise input timing without tick splitting. You can argue for either being better than the other.

## Is it cheating?

No. This mod is allowed for use by the demonlist.

When you beat a level, a small watermark in the top right of the end screen shows if SIP was used.

## Which settings should I use?

The defaults are fine. Input Refresh Rate only exists if you want to *limit* how precise your clicks are. It has nothing to do with the game's tick rate.

## Does it work in Platformer?

Yes. SIP predicts both the X and Y movement of inputs within the same normal tick, including Platformer acceleration, walls, slopes, moving ground, and mode-specific X movement. It still runs one vanilla-shaped tick and does not split it into extra ticks.

## Credits

- Thanks to syzzi for the original CBF idea, this was obviously heavily inspired by it. [CBF GitHub](https://github.com/theyareonit/Click-Between-Frames)

- Thanks to alex/sinc0s for logo inspo and permission

## Bugs/Questions

I'm not an expert modder or coder, so don't be surprised if you find any bugs. Please leave a [bug report](https://github.com/infinitekill/Superb-Input-Precision/issues/new?template=bug-report.yml) on the GitHub page if you have any issues.\
For questions, [ask here](https://github.com/infinitekill/Superb-Input-Precision/discussions/new?category=q-a) instead.
