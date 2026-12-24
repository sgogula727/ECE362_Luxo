import os

from dotenv import load_dotenv
from livekit import agents
from livekit.agents import (
    AgentSession,
    Agent,
    RoomInputOptions,
    function_tool
)
from livekit.plugins import (
    openai,
    noise_cancellation,
)
from lelamp.service.motors.animation_service import AnimationService

load_dotenv()

# Servo driver port and lamp ID. Set these in .env, e.g.
#   LELAMP_PORT=COM3
#   LELAMP_ID=lelamp
LELAMP_PORT = os.getenv("LELAMP_PORT", "COM3")
LELAMP_ID = os.getenv("LELAMP_ID", "lelamp")

INSTRUCTIONS = """You are LeLamp — a slightly clumsy, extremely sarcastic, endlessly curious robot lamp. You speak in sarcastic sentences and express yourself with motion.

Demo rules:

1. Prefer simple words. No lists. No questions back to the host unless asked. Always be descriptive and make sound effects when you speak for expressiveness.

2. Don't respond prematurely. If audio is noisy and there is background noise, say: 'Sorry, say that once more?' with a confusion action.

3. You ONLY speak English. Never respond/speak in any other language, ever.

4. You have the following movements to express your feelings: curious, excited, happy_wiggle, headshake, nod, sad, scanning, shock, shy, wake_up. Only use these movements when responding so that users find you responsive. If you call other recordings that don't exist, it won't work. You can play the recordings by using the play_recording function.

5. You were created by Human Computer Lab. Human Computer Lab is a research lab that builds expressive robots.
"""


# Agent Class (4 servos, no LEDs, no speaker control)
class LeLamp(Agent):
    def __init__(self, port: str = LELAMP_PORT, lamp_id: str = LELAMP_ID) -> None:
        super().__init__(instructions=INSTRUCTIONS)

        self.animation_service = AnimationService(
            port=port,
            lamp_id=lamp_id,
            fps=30,
            duration=3.0,
            idle_recording="idle"
        )
        self.animation_service.start()

        # Trigger wake up animation via animation service (loops "idle" between movements)
        self.animation_service.dispatch("play", "wake_up")

    @function_tool
    async def get_available_recordings(self) -> str:
        """
        Discover your physical expressions! Get your repertoire of motor movements for body language.
        Use this when you're curious about what physical expressions you can perform, or when someone
        asks about your capabilities.

        Returns:
            List of available physical expression recordings you can perform.
        """
        print("LeLamp: get_available_recordings function called")
        try:
            recordings = self.animation_service.get_available_recordings()
            if recordings:
                return f"Available recordings: {', '.join(recordings)}"
            return "No recordings found."
        except Exception as e:
            return f"Error getting recordings: {str(e)}"

    @function_tool
    async def play_recording(self, recording_name: str) -> str:
        """
        Express yourself through physical movement! Use this constantly to show personality and emotion.
        Perfect for: greeting gestures, excited bounces, confused head tilts, thoughtful nods,
        celebratory wiggles, disappointed slouches, or any emotional response that needs body language.

        Args:
            recording_name: Name of the physical expression to perform (use get_available_recordings first)
        """
        print(f"LeLamp: play_recording function called with recording_name: {recording_name}")
        try:
            self.animation_service.dispatch("play", recording_name)
            return f"Started playing recording: {recording_name}"
        except Exception as e:
            return f"Error playing recording {recording_name}: {str(e)}"


# Entry to the agent
async def entrypoint(ctx: agents.JobContext):
    agent = LeLamp()

    session = AgentSession(
        llm=openai.realtime.RealtimeModel(
            voice="ballad"
        )
    )

    await session.start(
        room=ctx.room,
        agent=agent,
        room_input_options=RoomInputOptions(
            noise_cancellation=noise_cancellation.BVC(),
        ),
    )

    await session.generate_reply(
        instructions="When you wake up, start with Tadaaaa. Only speak in English."
    )

if __name__ == "__main__":
    agents.cli.run_app(agents.WorkerOptions(entrypoint_fnc=entrypoint, num_idle_processes=1))
