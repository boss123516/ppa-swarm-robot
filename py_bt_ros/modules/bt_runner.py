import os
import pygame
from modules.agent import Agent


class BTRunner:
    def __init__(self, config):
        self.config = config
        self.bt_viz_cfg = config["bt_runner"].get("bt_visualiser", {})
        self.bt_tick_rate = config["bt_runner"]["bt_tick_rate"]

        self.visualizer_label = "BT Visualizer - unknown"

        pygame.init()

        if self.bt_viz_cfg.get("enabled", False):
            os.environ["SDL_VIDEO_WINDOW_POS"] = "0,30"  # top-left corner
            self.screen_height = self.bt_viz_cfg.get("screen_height", 500)
            self.screen_width = self.bt_viz_cfg.get("screen_width", 500)

            self.screen = pygame.display.set_mode(
                (self.screen_width, self.screen_height),
                pygame.RESIZABLE,
            )

            pygame.display.set_caption(self.visualizer_label)

            self.background_color = (224, 224, 224)

            from .bt_visualiser import BTViewer

            self.bt_visualiser = BTViewer(
                direction=self.bt_viz_cfg.get("direction", "Vertical")
            )

        self.clock = pygame.time.Clock()

        # Initialise
        self.reset()

    def _get_agent_label(self) -> str:
        """
        Return a readable label for this BT runner.

        Expected:
            /robot_1
            /robot_2
            ...
        """
        if self.agent is None:
            return "unknown"

        for attr in ["ros_namespace", "namespace", "agent_id", "name"]:
            value = getattr(self.agent, attr, None)
            if value:
                return str(value)

        # fallback: config value
        ros_namespace = self.config["agent"].get("namespaces", "unknown")
        return str(ros_namespace)

    def _update_visualizer_label(self):
        """
        Update pygame window title after Agent is created.
        """
        label = self._get_agent_label()
        self.visualizer_label = f"BT Visualizer - {label}"

        if self.bt_viz_cfg.get("enabled", False):
            pygame.display.set_caption(self.visualizer_label)

    def reset(self):
        # Initialization
        self.running = True
        self.paused = False
        self.agent = None

        ros_namespace = self.config["agent"].get("namespaces", [])

        # Initialize agent
        self.agent = Agent(ros_namespace)

        # Update pygame window title after namespace is known
        self._update_visualizer_label()

        # Provide global info and create BT
        scenario_path = self.config["scenario"].get("environment").replace(".", "/")
        behavior_tree_xml = (
            f"{os.path.dirname(os.path.dirname(os.path.abspath(__file__)))}"
            f"/{scenario_path}/{self.config['agent']['behavior_tree_xml']}"
        )

        self.agent.create_behavior_tree(str(behavior_tree_xml))

        # Also rename the BT root if possible, so the tree itself is distinguishable.
        if hasattr(self.agent, "tree") and self.agent.tree is not None:
            try:
                self.agent.tree.name = f"{self.agent.tree.name} [{self._get_agent_label()}]"
            except Exception:
                pass

    async def step(self):
        # Main bt_runner loop logic
        await self.agent.run_tree()
        self.clock.tick(self.bt_tick_rate)

    def close(self):
        if self.agent and hasattr(self.agent, "tree"):
            self.agent.halt_tree()

    def render(self):
        if self.bt_viz_cfg.get("enabled", False):
            self.bt_visualiser.render_tree(self.screen, self.agent.tree)

            # Draw robot label inside the pygame window as well.
            font = pygame.font.Font(None, 30)
            label_surface = font.render(self.visualizer_label, True, (0, 0, 0))
            self.screen.blit(label_surface, (10, 10))

            if self.paused:
                font = pygame.font.Font(None, 48)
                text = font.render("Paused", True, (255, 0, 0))
                self.screen.blit(text, (10, 45))

            pygame.display.flip()

    def handle_keyboard_events(self):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE or event.key == pygame.K_q:
                    self.running = False
                elif event.key == pygame.K_p:
                    self.paused = not self.paused