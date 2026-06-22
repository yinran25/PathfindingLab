from __future__ import annotations

import argparse
from dataclasses import dataclass, field

import pygame
from shapely.geometry import Polygon

from pathfinding_demo.config import (
    AUTO_STEP_INTERVAL,
    FAST_ANIMATION_LIMIT,
    FPS,
    GRID_VIEW_RECT,
    STEP_FLASH_DURATION,
    TA_VIEW_RECT,
    WINDOW_SIZE,
)
from pathfinding_demo.geometry.primitives import Point
from pathfinding_demo.grid.astar import grid_astar_steps
from pathfinding_demo.grid.model import GridModel
from pathfinding_demo.maps.presets import MAPS
from pathfinding_demo.maps.schema import build_configuration_space
from pathfinding_demo.navmesh.builder import build_navmesh
from pathfinding_demo.navmesh.point_location import SectorPointLocator
from pathfinding_demo.navmesh.ta_star import ta_star_steps
from pathfinding_demo.search.events import SearchStep

WHITE = (250, 251, 253)
CARD = (255, 255, 255)
PANEL = (238, 242, 247)
TEXT = (30, 41, 59)
MUTED = (100, 116, 139)
BORDER = (203, 213, 225)
BLACK = (29, 35, 44)
GRAY = (157, 165, 177)
GRID_LINE = (151, 162, 178)
TRI_LINE = (102, 116, 138)
PRIMARY = (37, 99, 235)
BLUE = (66, 133, 244)
ORANGE = (245, 158, 11)
RED = (239, 68, 68)
GREEN = (16, 185, 129)
PURPLE = (124, 58, 237)
FLASH = (254, 240, 138)


@dataclass
class Button:
    rect: pygame.Rect
    label: str
    action: str

    def draw(self, screen, font):
        primary = self.action in {"run_fast", "run_slow"}
        background = PRIMARY if primary else CARD
        foreground = WHITE if primary else TEXT
        outline = PRIMARY if primary else BORDER
        pygame.draw.rect(screen, background, self.rect, border_radius=9)
        pygame.draw.rect(screen, outline, self.rect, 1, border_radius=9)
        image = font.render(self.label, True, foreground)
        screen.blit(image, image.get_rect(center=self.rect.center))


@dataclass
class SearchTrack:
    name: str
    iterator: object | None = None
    step: SearchStep | None = None
    path: list[Point] | None = None
    finished: bool = False
    flash_current: set[object] = field(default_factory=set)
    flash_opened: set[object] = field(default_factory=set)
    flash_started: int = 0
    flash_until: int = 0

    def clear(self):
        self.iterator = None
        self.step = None
        self.path = None
        self.finished = False
        self.flash_current.clear()
        self.flash_opened.clear()
        self.flash_started = 0
        self.flash_until = 0


class DemoApplication:
    def __init__(self):
        pygame.init()
        pygame.display.set_caption("Pathfinding Lab — Grid A* vs TA*")
        self.screen = pygame.display.set_mode(WINDOW_SIZE)
        self.clock = pygame.time.Clock()
        self.font = pygame.font.SysFont("Microsoft YaHei UI", 17)
        self.small_font = pygame.font.SysFont("Microsoft YaHei UI", 14)
        self.title_font = pygame.font.SysFont("Microsoft YaHei UI", 22, bold=True)
        self.map_index = 0
        self.radius = 8
        self.status = "在任一地图中依次点击起点和终点"
        self.start: Point | None = None
        self.goal: Point | None = None
        self.running = False
        self.run_speed = "slow"
        self.fast_started = 0
        self.auto_elapsed = 0.0
        self.dragging_slider = False
        self.tracks = {"grid": SearchTrack("Grid A*"), "ta": SearchTrack("TA*")}
        self.buttons = self._make_buttons()
        self.rebuild()

    def _make_buttons(self):
        items = [
            ("快速动画", "run_fast"),
            ("慢速动画", "run_slow"),
            ("下一步", "step"),
            ("暂停", "pause"),
            ("重置", "reset"),
            ("切换地图", "map"),
        ]
        return [
            Button(pygame.Rect(34 + i * 126, 853, 114, 42), label, action)
            for i, (label, action) in enumerate(items)
        ]

    @property
    def map_def(self):
        return MAPS[self.map_index]

    def rebuild(self):
        self.radius = min(self.radius, self.map_def.max_radius)
        self.config = build_configuration_space(self.map_def, self.radius)
        self.grid = GridModel(self.config, self.map_def.grid_cell_size)
        self.mesh = build_navmesh(self.config)
        self.locator = SectorPointLocator(self.mesh, self.map_def.width, self.map_def.height)
        self._build_render_cache()
        self.clear_search(clear_points=True)

    def clear_search(self, clear_points=False):
        for track in self.tracks.values():
            track.clear()
        self.running = False
        self.run_speed = "slow"
        self.fast_started = 0
        self.auto_elapsed = 0.0
        if clear_points:
            self.start = None
            self.goal = None
            self.status = "在任一地图中依次点击起点和终点"

    def start_search(self, speed="slow"):
        if self.start is None or self.goal is None:
            self.status = "请先选择起点和终点"
            return False
        if not self.config.contains(self.start) or not self.config.contains(self.goal):
            self.status = "起点或终点落在障碍或半径禁区内"
            return False
        for track in self.tracks.values():
            track.clear()
        self.tracks["grid"].iterator = iter(grid_astar_steps(self.grid, self.start, self.goal))
        self.tracks["ta"].iterator = iter(
            ta_star_steps(self.mesh, self.locator, self.start, self.goal)
        )
        self.running = True
        self.run_speed = speed
        self.fast_started = pygame.time.get_ticks()
        self.auto_elapsed = AUTO_STEP_INTERVAL if speed == "slow" else 0.0
        self.status = (
            "快速动画将在 5 秒内展示完整结果"
            if speed == "fast"
            else "慢速动画正在同步播放"
        )
        return True

    def _advance_track(self, track, flash=False):
        if track.iterator is None or track.finished:
            return
        try:
            track.step = next(track.iterator)
            if track.step.candidate_path:
                track.path = track.step.candidate_path
            if flash:
                now = pygame.time.get_ticks()
                track.flash_current = (
                    {track.step.current_id} if track.step.current_id is not None else set()
                )
                track.flash_opened = set(track.step.opened_ids)
                track.flash_started = now
                track.flash_until = now + int(STEP_FLASH_DURATION * 1000)
            if track.step.finished:
                track.finished = True
        except StopIteration:
            track.finished = True

    def advance_pair(self, flash=False):
        if all(track.iterator is None for track in self.tracks.values()):
            if not self.start_search(self.run_speed):
                return
            if flash:
                self.running = False
        for track in self.tracks.values():
            self._advance_track(track, flash)
        if all(track.finished for track in self.tracks.values()):
            self.running = False
            grid_step, ta_step = self.tracks["grid"].step, self.tracks["ta"].step
            if grid_step and ta_step and grid_step.candidate_cost and ta_step.candidate_cost:
                self.status = (
                    f"搜索完成 · 网格路径比 TA* 长 "
                    f"{grid_step.candidate_cost - ta_step.candidate_cost:.1f}"
                )
            else:
                self.status = "搜索完成 · 至少一种表示未找到路径"

    def _handle_action(self, action):
        if action in {"run_fast", "run_slow"}:
            speed = "fast" if action == "run_fast" else "slow"
            if all(track.iterator is None or track.finished for track in self.tracks.values()):
                self.start_search(speed)
            else:
                self.running = True
                self.run_speed = speed
                self.fast_started = pygame.time.get_ticks()
        elif action == "step":
            self.running = False
            self.advance_pair(flash=True)
            if not all(track.finished for track in self.tracks.values()):
                self.status = "单步完成 · 闪烁项为本步扩展和新加入前沿"
        elif action == "pause":
            self.running = False
            self.status = "已暂停"
        elif action == "reset":
            self.clear_search(clear_points=True)
        elif action == "map":
            self.map_index = (self.map_index + 1) % len(MAPS)
            self.rebuild()

    def _view_to_map(self, mouse_pos):
        for rect_tuple in (GRID_VIEW_RECT, TA_VIEW_RECT):
            rect = pygame.Rect(rect_tuple)
            if rect.collidepoint(mouse_pos):
                return (
                    (mouse_pos[0] - rect.x) * self.map_def.width / rect.width,
                    (mouse_pos[1] - rect.y) * self.map_def.height / rect.height,
                )
        return None

    def _screen_point(self, point, rect_tuple):
        rect = pygame.Rect(rect_tuple)
        return (
            round(rect.x + point[0] / self.map_def.width * rect.width),
            round(rect.y + point[1] / self.map_def.height * rect.height),
        )

    def _slider_rect(self):
        return pygame.Rect(1060, 868, 350, 18)

    def _set_radius_from_mouse(self, mouse_x):
        rect = self._slider_rect()
        ratio = max(0.0, min(1.0, (mouse_x - rect.x) / rect.width))
        new_radius = int(round(ratio * self.map_def.max_radius))
        if new_radius != self.radius:
            self.radius = new_radius
            self.rebuild()
            self.status = f"半径已调整为 {self.radius}，两种表示已同步重建"

    def handle_event(self, event):
        if event.type == pygame.QUIT:
            return False
        if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
            return False
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if self._slider_rect().inflate(0, 24).collidepoint(event.pos):
                self.dragging_slider = True
                self._set_radius_from_mouse(event.pos[0])
                return True
            for button in self.buttons:
                if button.rect.collidepoint(event.pos):
                    self._handle_action(button.action)
                    return True
            point = self._view_to_map(event.pos)
            if point is not None:
                if not self.config.contains(point):
                    self.status = "该位置不可通行"
                elif self.start is None or self.goal is not None:
                    self.clear_search(clear_points=False)
                    self.start, self.goal = point, None
                    self.status = "已选择起点，请选择终点"
                else:
                    self.goal = point
                    self.status = "起终点就绪 · 请选择播放速度"
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            self.dragging_slider = False
        elif event.type == pygame.MOUSEMOTION and self.dragging_slider:
            self._set_radius_from_mouse(event.pos[0])
        return True

    def update(self, dt):
        if not self.running:
            return
        if self.run_speed == "slow":
            self.auto_elapsed += dt
            if self.auto_elapsed >= AUTO_STEP_INTERVAL:
                self.auto_elapsed -= AUTO_STEP_INTERVAL
                self.advance_pair()
            return
        elapsed = (pygame.time.get_ticks() - self.fast_started) / 1000.0
        if elapsed >= FAST_ANIMATION_LIMIT - 0.5:
            while self.running:
                self.advance_pair()
            return
        remaining = max(0.001, FAST_ANIMATION_LIMIT - elapsed)
        batch = max(1, round(0.12 / remaining * 220))
        if remaining < 0.5:
            batch = max(batch, 500)
        for _ in range(batch):
            if not self.running:
                break
            self.advance_pair()

    def _geometry_points(self, coords, rect_tuple):
        return [self._screen_point((float(x), float(y)), rect_tuple) for x, y in coords]

    def _local_points(self, coords, rect_tuple):
        return [
            (
                round(float(x) / self.map_def.width * rect_tuple[2]),
                round(float(y) / self.map_def.height * rect_tuple[3]),
            )
            for x, y in coords
        ]

    def _draw_geometry_surface(self, surface, geometry, color, rect_tuple, hole_color=None):
        if geometry.is_empty:
            return
        polygons = [geometry] if isinstance(geometry, Polygon) else list(geometry.geoms)
        for polygon in polygons:
            pygame.draw.polygon(surface, color, self._local_points(polygon.exterior.coords, rect_tuple))
            if hole_color is not None:
                for interior in polygon.interiors:
                    pygame.draw.polygon(
                        surface, hole_color, self._local_points(interior.coords, rect_tuple)
                    )

    def _build_render_cache(self):
        self.background_cache = {}
        self.line_cache = {}
        self.obstacle_cache = {}
        expanded_only = self.config.blocked.difference(self.map_def.obstacle_geometry)
        for key, rect_tuple in (("grid", GRID_VIEW_RECT), ("ta", TA_VIEW_RECT)):
            size = rect_tuple[2:]
            background = pygame.Surface(size)
            background.fill(WHITE)
            self._draw_geometry_surface(
                background, expanded_only, GRAY, rect_tuple, hole_color=WHITE
            )
            lines = pygame.Surface(size, pygame.SRCALPHA)
            if key == "grid":
                cell_w = rect_tuple[2] / self.grid.cols
                cell_h = rect_tuple[3] / self.grid.rows
                for col, row in self.grid.walkable:
                    cell_rect = pygame.Rect(
                        round(col * cell_w),
                        round(row * cell_h),
                        max(1, round(cell_w)),
                        max(1, round(cell_h)),
                    )
                    pygame.draw.rect(lines, GRID_LINE, cell_rect, 1)
            else:
                sx = rect_tuple[2] / self.map_def.width
                sy = rect_tuple[3] / self.map_def.height
                for triangle in self.mesh.triangles.values():
                    polygon = [
                        (round(x * sx), round(y * sy)) for x, y in triangle.vertices
                    ]
                    pygame.draw.polygon(lines, (*TRI_LINE, 230), polygon, 1)
            obstacles = pygame.Surface(size, pygame.SRCALPHA)
            self._draw_geometry_surface(
                obstacles, self.map_def.obstacle_geometry, BLACK, rect_tuple
            )
            self.background_cache[key] = background
            self.line_cache[key] = lines
            self.obstacle_cache[key] = obstacles

    def _flash_is_on(self, track):
        now = pygame.time.get_ticks()
        return now < track.flash_until and ((now - track.flash_started) // 120) % 2 == 0

    def _draw_grid_search(self, rect_tuple):
        track, rect = self.tracks["grid"], pygame.Rect(rect_tuple)
        cell_w, cell_h = rect.width / self.grid.cols, rect.height / self.grid.rows

        def cell_rect(cell):
            return pygame.Rect(
                round(rect.x + cell[0] * cell_w),
                round(rect.y + cell[1] * cell_h),
                max(1, round(cell_w)),
                max(1, round(cell_h)),
            )

        if track.step:
            for cell in track.step.closed_ids:
                pygame.draw.rect(self.screen, BLUE, cell_rect(cell))
            for cell in track.step.frontier_ids:
                pygame.draw.rect(self.screen, ORANGE, cell_rect(cell))
            if track.step.current_id is not None:
                pygame.draw.rect(self.screen, RED, cell_rect(track.step.current_id))
        if self._flash_is_on(track):
            for cell in track.flash_current | track.flash_opened:
                pygame.draw.rect(self.screen, FLASH, cell_rect(cell))

    def _draw_ta_search(self, rect_tuple):
        track = self.tracks["ta"]
        overlay = pygame.Surface((rect_tuple[2], rect_tuple[3]), pygame.SRCALPHA)
        sx, sy = rect_tuple[2] / self.map_def.width, rect_tuple[3] / self.map_def.height

        def points(triangle_id):
            return [
                (round(x * sx), round(y * sy))
                for x, y in self.mesh.triangles[triangle_id].vertices
            ]

        if track.step:
            for triangle_id in track.step.closed_ids:
                pygame.draw.polygon(overlay, (*BLUE, 130), points(triangle_id))
            for triangle_id in track.step.frontier_ids:
                pygame.draw.polygon(overlay, (*ORANGE, 145), points(triangle_id))
            if track.step.current_id is not None:
                pygame.draw.polygon(overlay, (*RED, 190), points(track.step.current_id))
        if self._flash_is_on(track):
            for triangle_id in track.flash_current | track.flash_opened:
                pygame.draw.polygon(overlay, (*FLASH, 225), points(triangle_id))
        self.screen.blit(overlay, rect_tuple[:2])

    def _draw_view(self, rect_tuple, track_key):
        rect = pygame.Rect(rect_tuple)
        self.screen.blit(self.background_cache[track_key], rect.topleft)
        if track_key == "grid":
            self._draw_grid_search(rect_tuple)
        else:
            self._draw_ta_search(rect_tuple)
        self.screen.blit(self.line_cache[track_key], rect.topleft)
        self.screen.blit(self.obstacle_cache[track_key], rect.topleft)
        track = self.tracks[track_key]
        if track.path:
            pygame.draw.lines(
                self.screen,
                PURPLE,
                False,
                [self._screen_point(point, rect_tuple) for point in track.path],
                4,
            )
        if self.start:
            pygame.draw.circle(self.screen, GREEN, self._screen_point(self.start, rect_tuple), 7)
        if self.goal:
            pygame.draw.circle(self.screen, RED, self._screen_point(self.goal, rect_tuple), 7)
        pygame.draw.rect(self.screen, BORDER, rect, 2, border_radius=3)

    def _draw_card(self, rect):
        pygame.draw.rect(self.screen, (218, 226, 236), rect.move(0, 4), border_radius=14)
        pygame.draw.rect(self.screen, CARD, rect, border_radius=14)
        pygame.draw.rect(self.screen, BORDER, rect, 1, border_radius=14)

    def _draw_track_metrics(self, track_key, x):
        track, step = self.tracks[track_key], self.tracks[track_key].step
        representation = (
            f"可行走网格 {len(self.grid.walkable)}"
            if track_key == "grid"
            else f"导航三角形 {len(self.mesh.triangles)}"
        )
        values = [
            representation,
            f"扩展 / 生成　{step.expanded_count} / {step.generated_count}" if step else "扩展 / 生成　—",
            f"最大前沿　{step.frontier_size}" if step else "最大前沿　—",
            f"纯搜索　{step.elapsed_ms:.2f} ms" if step else "纯搜索　—",
            f"路径长度　{step.candidate_cost:.2f}" if step and step.candidate_cost else "路径长度　—",
            "搜索完成" if step and step.finished else ("搜索中" if step else "待运行"),
        ]
        for index, value in enumerate(values):
            color = GREEN if index == 5 and step and step.finished else TEXT
            self.screen.blit(self.small_font.render(value, True, color), (x, 684 + index * 18))

    def draw(self):
        self.screen.fill(PANEL)
        self.screen.blit(self.title_font.render("Pathfinding Lab", True, TEXT), (34, 22))
        self.screen.blit(
            self.small_font.render("同一地图、同一半径，实时比较两种寻路表示", True, MUTED),
            (34, 54),
        )
        map_label = self.font.render(self.map_def.name, True, WHITE)
        badge = pygame.Rect(1440 - map_label.get_width() - 24, 24, map_label.get_width() + 20, 30)
        pygame.draw.rect(self.screen, PRIMARY, badge, border_radius=15)
        self.screen.blit(map_label, map_label.get_rect(center=badge.center))

        self._draw_card(pygame.Rect(20, 82, 714, 718))
        self._draw_card(pygame.Rect(746, 82, 714, 718))
        self.screen.blit(self.title_font.render("Grid A*", True, TEXT), (34, 94))
        self.screen.blit(self.small_font.render("规则网格 · 8 邻接", True, MUTED), (145, 101))
        self.screen.blit(self.title_font.render("TA*", True, TEXT), (760, 94))
        self.screen.blit(self.small_font.render("约束 Delaunay 三角网格", True, MUTED), (820, 101))
        self._draw_view(GRID_VIEW_RECT, "grid")
        self._draw_view(TA_VIEW_RECT, "ta")
        self._draw_track_metrics("grid", 34)
        self._draw_track_metrics("ta", 760)

        control = pygame.Rect(20, 816, 1440, 88)
        pygame.draw.rect(self.screen, CARD, control, border_radius=14)
        pygame.draw.rect(self.screen, BORDER, control, 1, border_radius=14)
        self.screen.blit(
            self.small_font.render(f"半径 {self.radius}　·　{self.status}", True, MUTED),
            (34, 824),
        )
        for button in self.buttons:
            button.draw(self.screen, self.small_font)
        slider = self._slider_rect()
        self.screen.blit(self.small_font.render("物体半径", True, TEXT), (974, 860))
        pygame.draw.line(self.screen, BORDER, slider.midleft, slider.midright, 5)
        ratio = self.radius / max(1, self.map_def.max_radius)
        pygame.draw.circle(
            self.screen,
            PRIMARY,
            (round(slider.x + ratio * slider.width), slider.centery),
            9,
        )
        self.screen.blit(
            self.small_font.render(
                f"慢速间隔 {AUTO_STEP_INTERVAL:.2f}s · 单步状态会闪烁", True, MUTED
            ),
            (1060, 890),
        )
        pygame.display.flip()

    def run(self, smoke_frames=None):
        active, frames = True, 0
        while active:
            dt = self.clock.tick(FPS) / 1000.0
            for event in pygame.event.get():
                active = self.handle_event(event)
                if not active:
                    break
            self.update(dt)
            self.draw()
            frames += 1
            if smoke_frames is not None and frames >= smoke_frames:
                break
        pygame.quit()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke", action="store_true")
    args = parser.parse_args()
    DemoApplication().run(5 if args.smoke else None)
