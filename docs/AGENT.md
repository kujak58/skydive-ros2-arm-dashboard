# Running a computer-use agent on the dashboard

The dashboard is made to be operated by a computer-use AI agent (it sees the
browser and presses buttons), with a person beside the arm. The agent gets
one short, fixed prompt. Everything else it needs to know is written on the
page itself (on the camera views, under the buttons, in refusals), so the
prompt does not change from task to task or from robot to robot.

## The prompt

Give the agent exactly this:

```
Follow the instruction in the INSTRUCTION box as soon as you can while the sign under it says "YOU SHOULD MOVE". While it says "YOU SHOULD WAIT (DO NOT MOVE)", do not press any control: keep watching the sign and continue when it changes back. Check the sign again before every action.
```

The task itself goes in the dashboard's **INSTRUCTION** box, for example
"Pick up the banana and put it in the area outlined with black tape." (the
box's text on a first visit). Change it at any time: the agent is told on
the page to read it again when it thinks it is done.

## Before you start (the person)

1. Start the robot side (see the README) and open the dashboard in the
   browser the agent controls. Make the window big enough that the camera
   views and all buttons fit without scrolling.
2. In **SETTINGS**: connect the arm, **TORQUE ON**, then **READY**. These
   controls are only in SETTINGS so that the agent does not press them; the
   page tells agents not to touch STOP and SETTINGS.
3. In **SETTINGS → DISPLAY**: show the cameras and give them roles. **WRIST**
   (a camera on the gripper) and **SIDE** (a camera beside the arm, looking
   across the table) get overlays written for the agent: the jaw opening and
   how firmly to grip on WRIST; the fingertips' height above the table and
   when to close on SIDE. A third camera from above (TOP) helps it find
   things.
4. Write the task in INSTRUCTION, start the agent with the prompt above, and
   press the sign to switch it to **YOU SHOULD MOVE**.

## While it runs

- Press the sign (→ **WAIT**) to pause the agent, for example to move an
  object or to rewrite the instruction. Typing in INSTRUCTION shows WAIT by
  itself until you leave the box.
- **STOP** (bottom right) stops the arm where it is. It is for you, not for
  the agent.
- Refused moves (out of reach, a collision, the table) are shown in red with
  the reason and what to try instead; the agent reads them there.

## Other robots

The prompt does not mention the B601-DM: it works for any robot this
dashboard drives (see "Other robots" in the README). If you add
advice for your robot, put it on the page (overlays, hints), not in the
prompt, so that it is in front of the agent when it matters.
