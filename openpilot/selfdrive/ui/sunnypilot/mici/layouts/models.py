"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import raylib_nb as rl

from openpilot.cereal import custom
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, get_selected_bundle
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state, device
from openpilot.selfdrive.ui.sunnypilot.model_info import (active_source, big_model_state, bundles_for_source, carrying_model,
                                                           default_model_name, model_cache_size_mb, model_info, queued_name,
                                                           refresh_in_progress, refresh_model_list)
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.widgets.scroller import NavScroller

def _model_info() -> tuple[str, str, str]:
  """(active model, info header, info text) for the panel. Runner-matched: the
  active line names what actually drives, and a notable big-model state takes
  the info pair."""
  source, active_name, other_name = model_info()
  state = big_model_state()
  _, _, carry_display = carrying_model()
  if carry_display is None:
    big = get_selected_bundle(ui_state.params, "chestnut")
    carry_display = big.displayName if big else default_model_name("chestnut")
  active_text = (carry_display or active_name).lower()
  if state == 'failed':
    return active_text, tr("big model"), tr("unavailable")
  if state == 'loading':
    return active_text, tr("big model"), tr("getting ready")
  header = tr("small model") if source == "chestnut" else tr("big model")
  return active_text, header, other_name.lower()


class CurrentModelInfo(Widget):
  def __init__(self):
    super().__init__()

    self.set_rect(rl.Rectangle(0, 0, 360, 180))

    header_color = rl.Color(255, 255, 255, int(255 * 0.9))
    subheader_color = rl.Color(255, 255, 255, int(255 * 0.9 * 0.65))
    max_width = int(self._rect.width - 20)
    active_text, info_header, info_text = _model_info()
    self.current_model_header = UnifiedLabel(tr("active model"), 48, max_width=max_width, text_color=header_color, font_weight=FontWeight.DISPLAY)
    self.current_model_text = UnifiedLabel(active_text, 32, max_width=max_width, text_color=subheader_color, font_weight=FontWeight.ROMAN, scroll=True)

    self.info_header = UnifiedLabel(info_header, 48, max_width=max_width, text_color=header_color, font_weight=FontWeight.DISPLAY)
    self.info_text = UnifiedLabel(info_text, 32, max_width=max_width, text_color=subheader_color, font_weight=FontWeight.ROMAN, scroll=True)

  def _render(self, _):
    self.current_model_header.set_position(self._rect.x + 20, self._rect.y - 10)
    self.current_model_header.render()

    self.current_model_text.set_position(self._rect.x + 20, self._rect.y + 68 - 25)
    self.current_model_text.render()

    self.info_header.set_position(self._rect.x + 20, self._rect.y + 114 - 30)
    self.info_header.render()

    self.info_text.set_position(self._rect.x + 20, self._rect.y + 161 - 25)
    self.info_text.render()

class ModelsLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self.focused_widget = None

    self.current_model_info = CurrentModelInfo()
    self._download_progress = "."
    self._download_frame = 0
    self._was_downloading = False
    self._selection_source: str | None = None

    self.select_model_btn = BigButton(tr("select model"))
    self.select_model_btn.set_click_callback(self._show_folders)

    self.refresh_btn = BigButton(tr("refresh models"))
    self.refresh_btn.set_click_callback(self._refresh_models)
    self._refresh_start: float | None = None

    self.cancel_download_btn = BigButton(tr("cancel download"))
    self.cancel_download_btn.set_click_callback(lambda: ui_state.params.remove("ModelManager_DownloadRef"))

    self.clear_cache_btn = BigButton(tr("clear cache"), value=f"{model_cache_size_mb():.1f} MB")
    self.clear_cache_btn.set_click_callback(self._confirm_clear_cache)
    self._cache_size_time = 0.0

    self.blendful_toggle = BigParamControl(tr("blendful (alpha)"), "Blendful",
                                           description=tr("Adds a gentle nudge toward lane center on top of the model's own steering, stronger when " +
                                                          "lane lines are clear. Yields around obstacles. Not available with the Default model."))

    self.nav_turn_toggle = BigParamControl(tr("nav turn desires"), "NavTurnDesire",
                                           description=tr("With a navigation route, signal for the route's next turn about 8 s ahead; above " +
                                                          "45 mph, from the lane you'll turn from, about 15 s ahead. Past 250 m it counts only " +
                                                          "in the outermost lane: above 55 mph, if Slowing for Route Turn doesn't show, slow " +
                                                          "down yourself. About 3 s before the turn, the car plans it if it can still slow to " +
                                                          "turning speed, else it goes straight, so signal before you pull away. Use alpha " +
                                                          "longitudinal, which slows " +
                                                          "for the turn: route turns never start while the car's own cruise control is on. " +
                                                          "Keep the blinker on until the turn starts; to call it off, switch the blinker off " +
                                                          "(gas only ends the slowdown). A blinker toward the turn never starts an automatic " +
                                                          "lane change, and a nudge changes lanes only above 20 mph: move into a turn lane " +
                                                          "before you signal."))
    self.nav_auto_turn_toggle = BigParamControl(tr("auto route turns (alpha)"), "NavAutoTurn",
                                                description=tr("With alpha longitudinal, slows for each route turn and turns right on its " +
                                                               "own from the curb lane; left turns wait for your blinker unless auto left " +
                                                               "turns is on. It can't see a " +
                                                               "bike lane behind a curb or posts: check for cyclists on your right before " +
                                                               "every turn. Before an automatic turn starts, gas or the other blinker calls it off, " +
                                                               "and so does switching off your blinker for it; after, steer (on a Tesla the brake " +
                                                               "also stops it: it turns steering off). " +
                                                               "Watch every turn."))
    self.nav_far_turn_toggle = BigParamControl(tr("auto left turns (alpha)"), "NavAutoTurnFarSide",
                                               description=tr("Needs auto route turns. Turns left on its own (right where traffic keeps " +
                                                              "left) only from the lane right beside a raised median or curb on that side, " +
                                                              "like a curbed left-turn bay or the left lane of a one-way street, on roads " +
                                                              "with a known posted limit of 45 mph or less, and not after stopping near the " +
                                                              "turn; elsewhere it slows and shows Signal for Route Turn. It can't see " +
                                                              "oncoming traffic, arrows or red lights: watch and brake (on a Tesla, braking " +
                                                              "turns steering off: finish the turn yourself). Turn it on while parked; with auto " +
                                                              "route turns switched on while driving, it comes on at the next stop."))
    self.nav_far_open_toggle = BigParamControl(tr("left turns on any road (alpha)"), "NavAutoTurnFarAnyRoad",
                                               description=tr("Needs auto left turns. Also turns left on its own (right where traffic keeps " +
                                                              "left) with no median or curb beside the car, as on a two-way road: straight " +
                                                              "across the oncoming lane. It can't see oncoming traffic and can't tell which " +
                                                              "lane it is in: watch every turn and brake for oncoming traffic (on a Tesla, " +
                                                              "braking turns steering off: finish the turn yourself). Where the route's lane " +
                                                              "guidance gives the turn to only some lanes, it still waits for your blinker. " +
                                                              "Turn it on while parked."))
    self.nav_turn_lane_toggle = BigParamControl(tr("auto turn lanes (alpha)"), "NavAutoTurnLane",
                                                description=tr("Needs auto route turns. Right turns only (left where traffic keeps left): " +
                                                               "from the curb lane, moves by itself into a turn lane that opens beside it " +
                                                               "before a route turn, showing Moving to Turn Lane, then turns from it. Never " +
                                                               "for left turns: to the camera, an oncoming lane can look like a left turn bay. " +
                                                               "It doesn't signal, which is illegal in most places: signal yourself where you " +
                                                               "can. It can take a bike lane, parking or a bus bay for a turn lane: watch every " +
                                                               "move. Once it moves, only steering against it keeps you in your lane (on a " +
                                                               "Tesla, braking turns steering off); the gas or the other blinker then calls off " +
                                                               "only the turn, and the car still slows for the corner. Set up without real " +
                                                               "drives yet: full attention at first. Turn it on while parked."))
    self.nav_exit_toggle = BigParamControl(tr("nav exit desires (alpha)"), "NavExitDesire",
                                           description=tr("Near a route exit or fork with lane guidance, a light steering nudge toward it has the car " +
                                                          "keep to that side of the split. Above 20 mph with your blinker on, a nudge " +
                                                          "changes lanes instead."))
    self.nav_auto_exit_toggle = BigParamControl(tr("auto exits (alpha)"), "NavAutoExit",
                                                description=tr("Needs nav exit desires and openpilot longitudinal. Takes a route exit " +
                                                               "or fork on the right (left where traffic keeps left) by itself, with no " +
                                                               "nudge, when the camera has seen the car in the outermost lane for 2 seconds " +
                                                               "and 50 m and still does, and shows Taking Exit. It never changes lanes to " +
                                                               "reach an exit, and where a lane opens beside you before the exit it waits " +
                                                               "for your nudge. Near the exit, either blinker, the gas, steering away from " +
                                                               "it, a car in that blind spot or a driver monitoring warning stops it for " +
                                                               "that exit, " +
                                                               "but once Taking Exit shows the car may still take the exit for a few " +
                                                               "seconds: steer to stay on the road. It doesn't slow for the ramp: watch the " +
                                                               "speed. Turn it on while parked."))
    self.phone_gps_toggle = BigParamControl(tr("phone GPS (alpha)"), "PhoneGps",
                                            description=tr("Navigation uses your iPhone's GPS in place of the comma's own, which " +
                                                           "hears little in some cars, and the comma's whenever the phone's stops. " +
                                                           "Needs an iPhone app that shares its GPS over Wi-Fi, such as GPS2IP in " +
                                                           "socket mode on port 11123, kept running in the background, and the " +
                                                           "comma on the iPhone's hotspot. Check it on the navigation page's GPS " +
                                                           "details."))

    self.main_items = [self.current_model_info, self.select_model_btn, self.cancel_download_btn, self.refresh_btn, self.clear_cache_btn,
                       self.blendful_toggle, self.nav_turn_toggle, self.nav_auto_turn_toggle, self.nav_far_turn_toggle, self.nav_turn_lane_toggle,
                       self.nav_far_open_toggle,
                       self.nav_exit_toggle, self.nav_auto_exit_toggle, self.phone_gps_toggle]
    self._scroller.add_widgets(self.main_items)

  @property
  def model_manager(self):
    return ui_state.sm["modelManagerSP"]

  def _get_grouped_bundles(self, bundles, favorites = None):
    folders = {}
    for bundle in bundles:
      folder = next((override.value for override in bundle.overrides if override.key == "folder"), "")
      folders.setdefault(folder, []).append(bundle)

    if favorites:
      for fav_bundle in [bundle for bundle in bundles if bundle.ref in favorites]:
        folders.setdefault("favorites", []).append(fav_bundle)

    return folders

  def _push_selection_view(self, items):
    scroller = NavScroller()
    scroller._scroller.add_widgets(items)
    gui_app.push_widget(scroller)

  def _show_folders(self):
    self.focused_widget = self.select_model_btn

    hardware_btns = []
    active = active_source()
    for source, label in (("qcom", tr("small models")), ("chestnut", tr("big models"))):
      bundle = get_selected_bundle(ui_state.params, source)
      value = (bundle.internalName if bundle else default_model_name(source)).lower()
      if source == active:
        value += f" ({tr('active')})"
      btn = BigButton(label.lower(), value=value)
      btn.set_click_callback(lambda s=source: self._select_hardware(s))
      hardware_btns.append(btn)
    self._push_selection_view(hardware_btns)

  def _select_hardware(self, source):
    self._selection_source = source

    favs = ui_state.params.get("ModelManager_Favs")
    favorites = set(favs.split(';')) if favs else set()

    bundles = bundles_for_source(source)
    if not bundles:
      gui_app.push_widget(BigDialog(title=tr("No models available"),
                                    description=tr("No models are available for this hardware yet. Connect to the internet and refresh the model list.")))
      return
    folders = self._get_grouped_bundles(bundles, favorites)

    folder_buttons = []
    default_btn = BigButton(default_model_name(source).lower())
    default_btn.set_click_callback(lambda s=source: self._select_default(s))
    folder_buttons.append(default_btn)

    for folder in sorted(folders.keys(), key=lambda f: max((bundle.index for bundle in folders[f]), default=-1), reverse=True):
      btn = BigButton(folder.lower())
      btn.set_click_callback(lambda f=folder: self._select_folder(f))
      if folder.lower() == "favorites":
        folder_buttons.insert(0, btn)
      else:
        folder_buttons.append(btn)
    self._push_selection_view(folder_buttons)

  def _pop_to_main(self):
    gui_app.pop_widgets_to(self)
    self._scroller.scroll_panel.set_offset(0.0)

  def _select_model(self, bundle):
    ui_state.params.put("ModelManager_DownloadRef", bundle.ref)
    self._pop_to_main()

  def _select_default(self, source):
    ui_state.params.remove(ACTIVE_BUNDLE_KEYS[source])
    self._pop_to_main()

  def _confirm_clear_cache(self):
    icon = gui_app.texture("icons_mici/settings/network/new/trash.png", 54, 64)
    gui_app.push_widget(BigConfirmationDialog(f"{tr('slide to')}\n{tr('clear cache')}", icon,
                                              lambda: ui_state.params.put_bool("ModelManager_ClearCache", True), red=True))

  def _refresh_models(self):
    refresh_model_list()
    self._refresh_start = time.monotonic()

  def _select_folder(self, folder_name):
    source = self._selection_source
    if source is None:  # folders are only reachable after picking a hardware
      return
    favs = ui_state.params.get("ModelManager_Favs")
    favorites = set(favs.split(';')) if favs else set()

    folders = self._get_grouped_bundles(bundles_for_source(source), favorites)
    bundles = sorted(folders.get(folder_name, []), key=lambda b: b.index, reverse=True)

    btns = []
    for bundle in bundles:
      btn = BigButton(bundle.displayName.lower())
      btn.set_click_callback(lambda b=bundle: self._select_model(b))
      btns.append(btn)
    self._push_selection_view(btns)

  def hide_event(self):
    super().hide_event()
    if self._was_downloading:
      device.set_override_interactive_timeout(None)
      self._was_downloading = False

  def show_event(self):
    super().show_event()
    self.blendful_toggle.refresh()
    self.nav_turn_toggle.refresh()
    self.nav_auto_turn_toggle.refresh()
    self.nav_far_turn_toggle.refresh()
    self.nav_far_open_toggle.refresh()
    self.nav_turn_lane_toggle.refresh()
    self.nav_exit_toggle.refresh()
    self.nav_auto_exit_toggle.refresh()
    self.phone_gps_toggle.refresh()

  def _update_state(self):
    super()._update_state()

    self.select_model_btn.set_enabled(ui_state.is_offroad())
    self.cancel_download_btn.set_visible(False)
    self.current_model_info.current_model_header._shimmer = False
    self.current_model_info.info_header._shimmer = False

    blendful_allowed = ui_state.active_runner_tinygrad
    if blendful_allowed:
      self.blendful_toggle.set_checked(ui_state.params.get_bool("Blendful"))
      self.blendful_toggle.set_enabled(True)
    else:
      self.blendful_toggle.set_checked(False)
      self.blendful_toggle.set_enabled(False)
    blendful_value = "" if blendful_allowed else tr("custom model only")
    if self.blendful_toggle.value != blendful_value:
      self.blendful_toggle.set_value(blendful_value)

    # automatic left turns work only with navigation and auto route turns on, and show as off without them, whatever the
    # param says. They can be switched off while driving, but on only while parked. So can automatic turn lanes.
    navigation, auto_turns = ui_state.params.get_bool("NavigationEnabled"), ui_state.params.get_bool("NavAutoTurn")
    far_checked = navigation and auto_turns and ui_state.params.get_bool("NavAutoTurnFarSide")
    self.nav_far_turn_toggle.set_checked(far_checked)
    self.nav_far_turn_toggle.set_enabled(navigation and auto_turns and (ui_state.is_offroad() or far_checked))
    far_value = "" if navigation and auto_turns else tr("needs navigation") if not navigation else tr("needs auto route turns")
    if self.nav_far_turn_toggle.value != far_value:
      self.nav_far_turn_toggle.set_value(far_value)
    # left turns on any road need automatic left turns, and are switched the same way
    open_checked = far_checked and ui_state.params.get_bool("NavAutoTurnFarAnyRoad")
    self.nav_far_open_toggle.set_checked(open_checked)
    self.nav_far_open_toggle.set_enabled(far_checked and (ui_state.is_offroad() or open_checked))
    open_value = "" if far_checked else tr("needs auto left turns")
    if self.nav_far_open_toggle.value != open_value:
      self.nav_far_open_toggle.set_value(open_value)
    lane_checked = navigation and auto_turns and ui_state.params.get_bool("NavAutoTurnLane")
    self.nav_turn_lane_toggle.set_checked(lane_checked)
    self.nav_turn_lane_toggle.set_enabled(navigation and auto_turns and (ui_state.is_offroad() or lane_checked))
    if self.nav_turn_lane_toggle.value != far_value:
      self.nav_turn_lane_toggle.set_value(far_value)
    # automatic exits work only with navigation and exit desires on, and show as off without them, whatever the param says
    exits = navigation and ui_state.params.get_bool("NavExitDesire")
    exit_checked = exits and ui_state.params.get_bool("NavAutoExit")
    self.nav_auto_exit_toggle.set_checked(exit_checked)
    self.nav_auto_exit_toggle.set_enabled(exits and (ui_state.is_offroad() or exit_checked))
    exit_value = "" if exits else tr("needs navigation") if not navigation else tr("needs nav exit desires")
    if self.nav_auto_exit_toggle.value != exit_value:
      self.nav_auto_exit_toggle.set_value(exit_value)
    # phone GPS works only with navigation on, and shows as off without it, whatever the param says
    self.phone_gps_toggle.set_checked(navigation and ui_state.params.get_bool("PhoneGps"))
    self.phone_gps_toggle.set_enabled(navigation)
    phone_value = "" if navigation else tr("needs navigation")
    if self.phone_gps_toggle.value != phone_value:
      self.phone_gps_toggle.set_value(phone_value)

    manager = self.model_manager
    self._download_frame += 1
    should_update = self._download_frame % (gui_app.target_fps / 2) == 0
    if should_update:
      self._download_progress = self._download_progress + "." if len(self._download_progress) < 3 else ""

    is_downloading = (manager.selectedBundle
                      and manager.selectedBundle.status == custom.ModelManagerSP.DownloadStatus.downloading)
    if self._was_downloading and not is_downloading:
      device.set_override_interactive_timeout(None)
    self._was_downloading = is_downloading

    # manager is offroad-only, so an onroad clear would never be serviced
    clearing = ui_state.params.get_bool("ModelManager_ClearCache")
    self.clear_cache_btn.set_enabled(ui_state.is_offroad() and not is_downloading and not clearing)
    if clearing:
      self.clear_cache_btn.set_value(tr("clearing..."))
      self._cache_size_time = 0.0  # refresh the size as soon as clearing finishes
    elif (now := time.monotonic()) - self._cache_size_time > 0.5:
      self._cache_size_time = now
      self.clear_cache_btn.set_value(f"{model_cache_size_mb():.1f} MB")

    # manager is offroad-only, so a refresh queued onroad would never be serviced
    refreshing = refresh_in_progress(self._refresh_start)
    self.refresh_btn.set_enabled(ui_state.is_offroad() and not is_downloading and not refreshing)
    self.refresh_btn.set_value(tr("fetching...") if refreshing else "")

    self.current_model_info.current_model_header.set_text(tr("active model"))
    active_text, info_header, info_text = _model_info()
    self.current_model_info.current_model_text.set_text(active_text)
    self.current_model_info.info_header.set_text(info_header)
    self.current_model_info.info_text.set_text(info_text)

    if manager.selectedBundle and manager.selectedBundle.status == custom.ModelManagerSP.DownloadStatus.failed:
      self.current_model_info.info_header.set_text(tr("error"))
      self.current_model_info.info_text.set_text(f"{manager.selectedBundle.internalName.lower()}  |  {tr('download failed')}")

    elif manager.selectedBundle and manager.selectedBundle.status == custom.ModelManagerSP.DownloadStatus.downloading:
      self.cancel_download_btn.set_visible(ui_state.params.get("ModelManager_DownloadRef") is not None)
      device.set_override_interactive_timeout(5)
      progress = 0.0
      count = 0
      verifying = False
      canceling = False
      resuming = False
      speed = 0.0
      for model in manager.selectedBundle.models:
        count += 1
        p = model.artifact.downloadProgress
        if p.status in (custom.ModelManagerSP.DownloadStatus.downloading,
                        custom.ModelManagerSP.DownloadStatus.verifying):
          progress += p.progress
          verifying = verifying or p.status == custom.ModelManagerSP.DownloadStatus.verifying
          canceling = canceling or p.canceling
          resuming = resuming or p.resuming
          speed = max(speed, p.speed)  # only one file downloads at a time, so the non-zero speed is the live one
        elif p.status in (custom.ModelManagerSP.DownloadStatus.downloaded,
                          custom.ModelManagerSP.DownloadStatus.cached):
          progress += 100.0

      header = tr("canceling...") if canceling else tr("verifying") if verifying else tr("resuming...") if resuming else tr("downloading")
      self.current_model_info.current_model_header.set_text(header)
      self.cancel_download_btn.set_text(tr("cancel verification") if verifying else tr("cancel download"))
      self.current_model_info.current_model_header._shimmer = True
      name_text = manager.selectedBundle.internalName.lower()
      if queued := queued_name(manager.selectedBundle.ref):
        name_text += f"  |  {queued.lower()} {tr('queued')}"
      self.current_model_info.current_model_text.set_text(name_text)
      self.current_model_info.info_header.set_text(tr("progress") + self._download_progress)
      self.current_model_info.info_header._shimmer = True
      progress_text = f"{progress/count:.2f}%"
      if not verifying and not canceling:
        progress_text += f"  |  {speed / 1024 ** 2:.1f} MB/s" if speed > 0 else "  |  --.- MB/s"
      self.current_model_info.info_text.set_text(progress_text)

    elif manager.selectedBundle and manager.selectedBundle.status == custom.ModelManagerSP.DownloadStatus.downloaded:
      self.current_model_info.info_header.set_text(tr("downloaded"))
      self.current_model_info.info_text.set_text(tr("downloaded"))
