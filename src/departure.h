#pragma once

// The opening cinematic, "The Adventure Begins" (story.h's Leaving stage): the Corolla leaving Cape Town on the N1 at
// golden hour, cut as a film's opening: authored shots in order, each placed round the car as it drives (the road
// autopilot has it), the low sun behind it in the west. Fixed shots are planted where the car will be in a few seconds
// and looked from a clear line of sight; rig shots ride with it.
//   departure (a high roadside camera looking back at the city, the car coming), wheel (a rig on the front quarter),
//   head-on (a long lens in the lane, the sun behind the car), the road ahead (behind and above, the title), tracking
//   (side on, a long lens pacing it), the pass (low on the verge, it flashes by), the crane (rising behind it to the
//   road and the mountains ahead, the subtitle, the fade).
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
