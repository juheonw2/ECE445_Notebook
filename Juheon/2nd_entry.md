# September 22nd, 2026
**Author** Juheon Woo

## Objective
- Had a conversation with the machine shop regarding the mechanical parts of the project. This includes the design of the casing (black plastic box casing), and the object used to mount the box and the design on the cane.
At the current stage, we estimate the PCB to be 100mm x 100m or at the minimum 80mm x 80mm. Both fits well with the plastic box casing they already have at the machine shop. The PCB needs 4 places for screw on each side
of the corner. The screw placements will have to be 0.25 inches away from each end of the PCB.

![PCB Dimension](pcb_dimension.png)

- In addition, the machine shop suggested using a speaker instead of a motor, or to use both to give feedback to the user. Even a dime sized coin motor can get to big to mount on a cane which has a very narrow grip, 
and having 2 coin motors for each direction can definitely make the grip too wide for the user to comfortably grip. We are thinking more towards the speaker approach now, since that seems the most intuitive for the user,
and it is clear and easy to test. We have decided for now to use both motor and speaker and later decide which would suit better for our purpose. The speaker would be mounted on the top plane of the encasing and face the 
user and have a clear line of communication.

![Speaker version implementation](speaker_version.png)

- The machine shop also adviced us to have all of our ports on the same side of a board, which is gonna make things much easier for the machine shop and also possibly decreases the mechanical complexity
of our design. So far, we only have one USB C port planned for the charger. Other openings on the box include certain wirings that would connect to the speaker and the ToF sensor which might live in a different plane
than the actual PCB. Lastly, there will be a ON/OFF switch at the bottom of the box for power on and off function.
