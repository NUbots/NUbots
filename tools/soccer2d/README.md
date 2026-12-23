# soccer2d

A fast 2D simulator of our behaviour, for tuning it over many games. The robots run the same decision code as on the
field, included from the modules' headers (`play_ball.hpp`, `positions.hpp`, `roles.hpp`, `play_evaluation.hpp`), with
their settings read from `PlayBall.yaml`. What the RL skills do is modelled from measurements in NUSim, rather than what
they are asked to do: how far off kicks and first-time passes go, how often a pass is trapped, how fast a dribble goes and
how often the ball is lost, how fast the walk is, and how often robots that touch fall over. A kicked ball rolls on
at 0.79 of its speed and slows by 0.58 m/s², a standing robot takes 0.4 s to set off, and a kick with an opponent on the
ball is often blocked. Robots see each other up to about 0.3 m out, and an error lasts about a second (`skill.see_noise`,
`skill.see_time`).

## Usage

From the root of the repository (it needs Eigen and a C++20 compiler, but none of NUClear):

```sh
g++ -std=c++20 -O3 -march=native -DNDEBUG -I. -Ishared -I/usr/include/eigen3 tools/soccer2d/soccer2d.cpp \
    -o tools/soccer2d/soccer2d -lpthread
tools/soccer2d/soccer2d games=48 home.goalie_out=1.0 away.goalie_out=0
tools/soccer2d/tune.py
```

Settings are given as `home.<name>=<value>` or `away.<name>=<value>`, by the names in the headers' `Config` structs. Each
game is ten minutes, and the results come out as JSON. `SOCCER2D_THREADS` limits the threads.

`SOCCER2D_PASSES=<file>` and `SOCCER2D_CONTACTS=<file>` log every pass with what became of it, and every contact between
robots.

`tune.py` searches for better settings of the ones listed in it, against a scripted opponent (`chaser`) and ourselves, and
checks the result on games it has not seen. The settings keep their names and meanings, so what it finds can be read,
argued with and copied into the YAML. The scripted opponent is set so that goals, contacts and falls come out about as they
do in NUSim against HTWK.

## Limits

It is only as good as the measurements. It has no legs, vision or localisation, and has only been compared with a few
NUSim matches. Use it to choose what to try, then check that in NUSim.
