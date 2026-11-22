# How we work

The short version: `main` always works. Every change goes on its own branch, and it joins `main` through a pull request that a teammate has looked at.

## The loop for every task

**1. Pick a task.** Open the Issues tab on GitHub, pick an issue, and assign yourself. If your task has no issue yet, make one. This way two people never do the same work.

**2. Get the newest code.**

```bash
git switch main
git pull
```

**3. Make a branch** named `yourname/short-task`.

```bash
git switch -c neha/box-estimator
```

**4. Work, and commit in small steps.** Each commit message says what changed.

```bash
git add src/maze_pusher/maze_pusher/box_estimator.py
git commit -m "Box estimator: tag pose to box center"
```

**5. Push your branch.**

```bash
git push -u origin neha/box-estimator
```

**6. Open a pull request.** GitHub shows a "Compare & pull request" button after you push. Fill in the short template. Write `Closes #4` (your issue number), so the issue closes when the pull request merges.

**7. A teammate reviews it.** They read the change, ask questions in comments, and click Approve.

**8. Merge it.** Click "Squash and merge". GitHub deletes the branch for you. Then update your computer:

```bash
git switch main
git pull
```

## Rules

- Never push straight to `main`. GitHub can't block this on our free private repo, so it's on each of us.
- One task per branch. Keep pull requests small; about one day of work is a good size.
- Pull `main` before every robot session, and run the robot from `main`. If you want to test your branch on the robot, tell the team first.
- After a robot session, commit what you measured (camera transform, push errors, maze sizes) in a pull request that same day.
- Don't put `build/`, `install/`, `log/`, rosbags, or videos in git. The `.gitignore` file already blocks most of these. Videos and rosbags go in the team Drive folder (link in [results/README.md](results/README.md)).
- Don't edit `src/ros2_aruco/`. It is staff code. If it needs a change, open an issue first.
- Write decisions down in the issue or pull request, not only in the group chat, so everyone can find them later.

## If git says there is a conflict

A conflict means you and a teammate changed the same lines. Bring the newest `main` into your branch:

```bash
git switch main
git pull
git switch neha/box-estimator
git merge main
```

Open each file that git lists. Look for the lines between `<<<<<<<`, `=======`, and `>>>>>>>`. Keep the right version, and delete those three marker lines. Then finish the merge:

```bash
git add src/maze_pusher/maze_pusher/box_estimator.py
git commit
git push
```

If you aren't sure which version is right, ask the teammate who wrote the other one. Never delete their work just to make the conflict go away.
