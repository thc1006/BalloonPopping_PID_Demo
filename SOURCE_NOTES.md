# Source and design notes

The visual language was derived from the attached BalloonPoppingLeaderboard source:

- leaderboard background and card palette
- blue action color and muted text color
- trajectory replay toolbar, timeline, and debug-panel conventions

The teaching UI uses the competition action concepts from the workshop material:

- `tvc`: two gimbal-angle commands
- `roll`: one roll-torque command

The browser model deliberately focuses on one Roll axis because TVC is an angle command while Roll is a torque command; presenting them as interchangeable would be misleading.
