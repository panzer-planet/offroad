#pragma once

// The opening cinematic, "The Adventure Begins" (story.h's Leaving stage): the Corolla leaving Cape Town, up the M5 and
// over the flyover onto the N1 at golden hour, cut as a film's opening: authored shots in order, each placed round the
// car as it drives (the road autopilot has it), the low sun in the west and Table Mountain behind it to the south-west.
// Fixed shots are planted along the route where the car will be in a few seconds; rig shots ride with it.
//   the postcard (a long lens off the M5, the car under the mountain), wheel (a rig on the front quarter), tracking
//   (side on, a long lens pacing it, its flank in the sun), head-on (a long lens in the lane, the car coming onto the
//   ramp), the road ahead (behind and above, the ramp climbing, the title), the pass (low on the verge, it flashes by),
//   backlit (off the right flank, the sunset sky), the deck (on the flyover's shoulder, the car coming at the lens with
//   the mountain behind), the crane (ahead of it, drawing away and rising: the car comes on with the mountain and the
//   sunset behind it, the subtitle, the fade).
struct DepartureView
{
	float eye[3], at[3];
	float fov;          // vertical, degrees
	float focus, blur;  // the depth of field (render.h renderSetFocus)
	float black;        // 0..1 over the picture
};

// The car placed and launched: starts the sequence.
void departureStart();
// Once a frame, after the physics: where the camera is.
DepartureView departureFrame(float dt);
float departureTime();   // s into it
float departureLength(); // s it runs
