import os
import copy
import time
import pygame
from modules.agent import Agent
from modules.base_bt_nodes import Status
from ppa_planner.ppa_bt_constructor import expand_behavior_tree_byLLM, find_failed_conditions
from ppa_direct_planner.llm_direct_bt_constructor import expand_behavior_tree_byLLM_direct


class BTRunner:
    def __init__(self, config, user_command=None):
        self.config = config
        self.bt_viz_cfg = config['bt_runner'].get('bt_visualiser', {})
        self.bt_tick_rate = config['bt_runner']['bt_tick_rate']
        self.user_command = user_command
        self.tree_expanded = False

        gen_mode = config.get('bt_runner', {}).get('generation_mode', 'pa_bt')
        if gen_mode == 'llm_direct':
            self.expand_fn = expand_behavior_tree_byLLM_direct
            print(f"[BTRunner] Generation mode: LLM-Direct")
        elif gen_mode in ('step', 'recursive','one_step'):
            self.expand_fn = lambda tree, **_: tree
            print(f"[BTRunner] Generation mode: {gen_mode.upper()} (pre-generated BT)")
        else:
            self.expand_fn = expand_behavior_tree_byLLM
            print(f"[BTRunner] Generation mode: PA-BT")

        pygame.init()
        if self.bt_viz_cfg.get('enabled', False):
            os.environ['SDL_VIDEO_WINDOW_POS'] = "0,30"
            self.screen_height = self.bt_viz_cfg.get('screen_height', 500)
            self.screen_width = self.bt_viz_cfg.get('screen_width', 500)
            self.screen = pygame.display.set_mode((self.screen_width, self.screen_height), pygame.RESIZABLE)
            self.background_color = (224, 224, 224)
            from .bt_visualiser import BTViewer
            self.bt_visualiser = BTViewer(direction=self.bt_viz_cfg.get('direction', 'Vertical'))
        self.clock = pygame.time.Clock()
        self.reset()

    def reset(self):
        self.running = True
        self.paused = False
        self.agent = None
        self.tree_expanded = False

        ros_namespace = self.config['agent'].get('namespaces', [])
        self.agent = Agent(ros_namespace)

        scenario_path = self.config['scenario'].get('environment').replace('.', '/')
        behavior_tree_xml = f"{os.path.dirname(os.path.dirname(os.path.abspath(__file__)))}/{scenario_path}/{self.config['agent']['behavior_tree_xml']}"
        self.agent.create_behavior_tree(str(behavior_tree_xml))

        print("[BTRunner] Waiting for grid_state...")
        while "grid_state" not in self.agent.blackboard:
            time.sleep(0.1)
        print("[BTRunner] grid_state received")

        if self.user_command:
            self.agent.blackboard['user_command'] = self.user_command
        self._initial_blackboard = copy.deepcopy(self.agent.blackboard)

    async def step(self):
        self.agent.blackboard.pop("reach_targets", None)
        result = await self.agent.run_tree()

        if result == Status.FAILURE:
            failed_conditions = find_failed_conditions(self.agent.blackboard)
            if failed_conditions:
                for failed_condition in failed_conditions:
                    self.agent.tree = self.expand_fn(
                        tree=self.agent.tree,
                        failed_condition=failed_condition,
                        agent=self.agent,
                        blackboard=self.agent.blackboard
                    )

        self.clock.tick(self.bt_tick_rate)

    def close(self):
        pass

    def render(self):
        if self.bt_viz_cfg.get('enabled', False):
            self.bt_visualiser.render_tree(self.screen, self.agent.tree)
            if self.paused:
                font = pygame.font.Font(None, 48)
                text = font.render("Paused", True, (255, 0, 0))
                self.screen.blit(text, (10, 10))
            pygame.display.flip()

    def handle_keyboard_events(self):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            elif event.type == pygame.KEYDOWN:
                if event.key in (pygame.K_ESCAPE, pygame.K_q):
                    self.running = False
                elif event.key == pygame.K_p:
                    self.paused = not self.paused
