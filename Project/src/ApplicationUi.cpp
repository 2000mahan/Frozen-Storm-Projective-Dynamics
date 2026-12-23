#include "Application.h"

#include <imgui.h>
#include <polyscope/polyscope.h>

#include <cmath>

namespace frozen_storm
{

namespace
{

void setColor(ImGuiStyle &style, const ImGuiCol color, const ImVec4 value)
{
    style.Colors[color] = value;
}

}

void Application::applyInterfaceStyle()
{
    ImGuiStyle &style = ImGui::GetStyle();
    style.WindowRounding = 14.0f;
    style.ChildRounding = 10.0f;
    style.FrameRounding = 7.0f;
    style.PopupRounding = 10.0f;
    style.ScrollbarRounding = 8.0f;
    style.GrabRounding = 7.0f;
    style.WindowBorderSize = 0.0f;
    style.FrameBorderSize = 0.0f;
    style.ItemSpacing = ImVec2(10.0f, 9.0f);
    style.WindowPadding = ImVec2(18.0f, 16.0f);
    style.FramePadding = ImVec2(10.0f, 7.0f);

    setColor(style, ImGuiCol_WindowBg, ImVec4(0.025f, 0.030f, 0.045f, 0.94f));
    setColor(style, ImGuiCol_ChildBg, ImVec4(0.055f, 0.065f, 0.090f, 0.92f));
    setColor(style, ImGuiCol_FrameBg, ImVec4(0.095f, 0.110f, 0.145f, 1.0f));
    setColor(style, ImGuiCol_FrameBgHovered, ImVec4(0.140f, 0.180f, 0.220f, 1.0f));
    setColor(style, ImGuiCol_FrameBgActive, ImVec4(0.175f, 0.230f, 0.270f, 1.0f));
    setColor(style, ImGuiCol_Button, ImVec4(0.075f, 0.390f, 0.420f, 1.0f));
    setColor(style, ImGuiCol_ButtonHovered, ImVec4(0.105f, 0.540f, 0.550f, 1.0f));
    setColor(style, ImGuiCol_ButtonActive, ImVec4(0.055f, 0.290f, 0.320f, 1.0f));
    setColor(style, ImGuiCol_Header, ImVec4(0.070f, 0.235f, 0.255f, 1.0f));
    setColor(style, ImGuiCol_HeaderHovered, ImVec4(0.100f, 0.355f, 0.365f, 1.0f));
    setColor(style, ImGuiCol_Tab, ImVec4(0.055f, 0.075f, 0.105f, 1.0f));
    setColor(style, ImGuiCol_TabHovered, ImVec4(0.100f, 0.360f, 0.370f, 1.0f));
    setColor(style, ImGuiCol_TabActive, ImVec4(0.075f, 0.270f, 0.290f, 1.0f));
    setColor(style, ImGuiCol_CheckMark, ImVec4(0.300f, 0.900f, 0.800f, 1.0f));
    setColor(style, ImGuiCol_SliderGrab, ImVec4(0.300f, 0.780f, 0.720f, 1.0f));
    setColor(style, ImGuiCol_SliderGrabActive, ImVec4(0.450f, 0.950f, 0.850f, 1.0f));
    setColor(style, ImGuiCol_Text, ImVec4(0.900f, 0.930f, 0.970f, 1.0f));
    setColor(style, ImGuiCol_TextDisabled, ImVec4(0.470f, 0.530f, 0.620f, 1.0f));
}

void Application::drawInterface()
{
    if (!style_initialized_)
    {
        applyInterfaceStyle();
        style_initialized_ = true;
    }

    drawTopBar();
    drawControlDock();
    drawInspector();
    drawTransportBar();
}

void Application::drawTopBar()
{
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration |
                                   ImGuiWindowFlags_NoMove |
                                   ImGuiWindowFlags_NoSavedSettings;
    const float width = ImGui::GetIO().DisplaySize.x - 36.0f;
    ImGui::SetNextWindowPos(ImVec2(18.0f, 16.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(width, 58.0f), ImGuiCond_Always);
    ImGui::Begin("##top_bar", nullptr, flags);

    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "FROZEN_STORM");
    ImGui::SameLine();
    ImGui::TextDisabled("/  FROZEN STORM SCENARIO");

    const float right_start = ImGui::GetWindowWidth() - 300.0f;
    ImGui::SameLine(right_start);
    ImGui::TextColored(ImVec4(0.98f, 0.72f, 0.35f, 1.0f), "WIND PREVIEW");
    ImGui::SameLine();
    ImGui::TextDisabled("v0.1");

    ImGui::End();
}

void Application::drawControlDock()
{
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration |
                                   ImGuiWindowFlags_NoMove |
                                   ImGuiWindowFlags_NoSavedSettings;
    const float height = ImGui::GetIO().DisplaySize.y - 122.0f;
    ImGui::SetNextWindowPos(ImVec2(18.0f, 88.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(345.0f, height), ImGuiCond_Always);
    ImGui::Begin("##control_dock", nullptr, flags);

    ImGui::TextColored(ImVec4(0.90f, 0.93f, 0.98f, 1.0f), "CONTROL DOCK");
    ImGui::TextDisabled("Tune the live deformable scene and its storm forces.");
    ImGui::Spacing();

    if (ImGui::BeginTabBar("control_tabs", ImGuiTabBarFlags_FittingPolicyScroll))
    {
        if (ImGui::BeginTabItem("SCENE"))
        {
            drawSceneTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("SIMULATION"))
        {
            drawSimulationTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("APPEARANCE"))
        {
            drawAppearanceTab();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }

    ImGui::End();
}

void Application::drawSceneTab()
{
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "STORM SETUP");
    ImGui::TextWrapped("Elsa and Anna stand at the castle entrance while wind-driven snow surrounds them. Projective Dynamics drives Elsa's two cape layers and Anna's complete outer cape.");
    ImGui::Spacing();

    ImGui::BeginChild("asset_manifest", ImVec2(0.0f, 126.0f), true);
    ImGui::TextColored(ImVec4(0.98f, 0.72f, 0.35f, 1.0f), "IMPORTED ASSETS");
    ImGui::Separator();
    ImGui::Text("Elsa");
    ImGui::SameLine(130.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "GLB / TEXTURED");
    ImGui::Text("Anna");
    ImGui::SameLine(130.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "GLB / TEXTURED");
    ImGui::Text("Castle");
    ImGui::SameLine(130.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "GLB / TEXTURED");
    ImGui::Text("PD deformable");
    ImGui::SameLine(130.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "ELSA LAYERS + ANNA CAPE");
    ImGui::EndChild();

    ImGui::Spacing();
    if (ImGui::Button("RELOAD ASSET SCENE", ImVec2(-1.0f, 0.0f)))
        rebuildScenario();
    ImGui::TextDisabled("The supplied Elsa, Anna, and castle GLBs are loaded from Project/.");

    ImGui::Spacing();
    ImGui::BeginChild("scene_layers", ImVec2(0.0f, 148.0f), true);
    ImGui::TextColored(ImVec4(0.98f, 0.72f, 0.35f, 1.0f), "SCENE LAYERS");
    ImGui::Separator();
    ImGui::Text("Characters");
    ImGui::SameLine(210.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "IMPORTED ELSA + ANNA");
    ImGui::Text("PD deformable layer");
    ImGui::SameLine(210.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "3 PD CAPE LAYERS");
    ImGui::Text("Atmosphere");
    ImGui::SameLine(210.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "SNOW PARTICLES");
    ImGui::EndChild();
}

void Application::drawSimulationTab()
{
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.98f, 0.72f, 0.35f, 1.0f), "STORM CONTROLS");
    ImGui::TextWrapped("A heavy blizzard drives the snow field. Projective Dynamics runs live on Elsa's two cape layers and Anna's complete outer cape at 60 Hz with bending, gravity, and wind. Collision processing is temporarily disabled for performance.");
    ImGui::Spacing();

    if (ImGui::Button(storm_running_ ? "PAUSE STORM" : "PLAY STORM", ImVec2(-1.0f, 0.0f)))
        storm_running_ = !storm_running_;

    float wind_strength = static_cast<float>(wind_strength_);
    float time_scale = static_cast<float>(time_scale_);
    ImGui::PushItemWidth(-1.0f);
    if (ImGui::SliderFloat("Wind strength", &wind_strength, 0.0f, 3.0f, "%.2f"))
        wind_strength_ = wind_strength;
    if (ImGui::SliderFloat("Time scale", &time_scale, 0.1f, 2.5f, "%.2f"))
        time_scale_ = time_scale;
    ImGui::PopItemWidth();

    if (ImGui::Button("RESET STORM", ImVec2(-1.0f, 0.0f)))
        resetStorm();

    ImGui::Spacing();
    ImGui::BeginChild("module_list", ImVec2(0.0f, 178.0f), true);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "SCENARIO PIPELINE");
    ImGui::Separator();
    ImGui::Text("01  Character scene");
    ImGui::SameLine(210.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "READY");
    ImGui::Separator();
    ImGui::Text("02  Wind preview");
    ImGui::SameLine(210.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "LIVE");
    ImGui::Separator();
    ImGui::Text("03  Projective solver");
    ImGui::SameLine(210.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "LIVE");
    ImGui::Separator();
    ImGui::Text("04  Three-cape deformation");
    ImGui::SameLine(210.0f);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "LIVE");
    ImGui::Separator();
    ImGui::Text("05  Collision processing");
    ImGui::SameLine(210.0f);
    if (cloth_collision_)
        ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "LIVE");
    else
        ImGui::TextColored(ImVec4(0.55f, 0.60f, 0.70f, 1.0f), "OFF");
    ImGui::EndChild();
}

void Application::drawAppearanceTab()
{
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.70f, 0.55f, 1.0f, 1.0f), "STORM LAYERS");
    ImGui::Spacing();

    if (ImGui::Checkbox("Outer garment edges", &show_cape_wireframe_))
    {
        if (cape_surface_ != nullptr)
            cape_surface_->setEdgeWidth(show_cape_wireframe_ ? 1.0 : 0.0);
        if (elsa_inner_cape_surface_ != nullptr)
            elsa_inner_cape_surface_->setEdgeWidth(show_cape_wireframe_ ? 1.0 : 0.0);
        if (anna_cape_surface_ != nullptr)
            anna_cape_surface_->setEdgeWidth(show_cape_wireframe_ ? 1.0 : 0.0);
    }
    if (ImGui::Checkbox("Cloth collision", &cloth_collision_))
    {
        for (ProjectiveDynamicsSolver *solver : {&cape_solver_, &elsa_inner_cape_solver_, &anna_cape_solver_})
        {
            solver->setCollideWithGround(cloth_collision_);
            solver->setCollideWithBody(cloth_collision_);
        }
    }
    if (ImGui::Checkbox("Show character", &show_character_))
        updateScenario(0.0);
    if (ImGui::Checkbox("Show castle", &show_castle_))
        updateScenario(0.0);
    if (ImGui::Checkbox("Show snow", &show_snow_))
        updateScenario(0.0);

    ImGui::PushItemWidth(-1.0f);
    if (ImGui::Combo("Outer garment material", &material_index_, material_names_, 3))
    {
        if (cape_surface_ != nullptr)
            cape_surface_->setMaterial(material_names_[material_index_]);
        if (elsa_inner_cape_surface_ != nullptr)
            elsa_inner_cape_surface_->setMaterial(material_names_[material_index_]);
        if (anna_cape_surface_ != nullptr)
            anna_cape_surface_->setMaterial(material_names_[material_index_]);
    }
    ImGui::PopItemWidth();

    ImGui::Spacing();
    if (ImGui::Button("RESET CAMERA", ImVec2(-1.0f, 0.0f)))
        resetCamera();

    ImGui::Spacing();
    ImGui::TextWrapped("Elsa's outer and inner cape layers plus Anna's complete outer cape are deformable. Each uses fixed attachments, stretch and bending constraints, gravity, and wind. Collision processing is temporarily disabled so the Projective Dynamics solves can run without contact overhead.");
}

void Application::drawInspector()
{
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration |
                                   ImGuiWindowFlags_NoMove |
                                   ImGuiWindowFlags_NoSavedSettings;
    const float height = ImGui::GetIO().DisplaySize.y - 122.0f;
    ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x - 288.0f, 88.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(270.0f, height), ImGuiCond_Always);
    ImGui::Begin("##inspector", nullptr, flags);

    ImGui::TextColored(ImVec4(0.90f, 0.93f, 0.98f, 1.0f), "INSPECTOR");
    ImGui::TextDisabled("Current storm snapshot");
    ImGui::Spacing();

    ImGui::BeginChild("scene_card", ImVec2(0.0f, 148.0f), true);
    ImGui::TextColored(ImVec4(0.98f, 0.72f, 0.35f, 1.0f), "FROZEN STORM");
    ImGui::Separator();
    ImGui::Text("Characters");
    ImGui::SameLine(155.0f);
    ImGui::Text("%s", show_character_ ? "VISIBLE" : "HIDDEN");
    ImGui::Text("Castle");
    ImGui::SameLine(155.0f);
    ImGui::Text("%s", show_castle_ ? "VISIBLE" : "HIDDEN");
    ImGui::Text("Elsa outer vertices");
    ImGui::SameLine(155.0f);
    ImGui::Text("%d", static_cast<int>(cape_.vertices.rows()));
    ImGui::Text("Elsa inner vertices");
    ImGui::SameLine(155.0f);
    ImGui::Text("%d", static_cast<int>(elsa_inner_cape_.vertices.rows()));
    ImGui::Text("Anna cape vertices");
    ImGui::SameLine(155.0f);
    ImGui::Text("%d", static_cast<int>(anna_cape_.vertices.rows()));
    ImGui::Text("Snow particles");
    ImGui::SameLine(155.0f);
    ImGui::Text("%d", static_cast<int>(snow_positions_.size()));
    ImGui::Text("Wind");
    ImGui::SameLine(155.0f);
    ImGui::Text("%.2f", wind_strength_);
    ImGui::Text("PD layers (all capes)");
    ImGui::SameLine(155.0f);
    ImGui::Text("%d", static_cast<int>(cape_solver_ready_) +
                           static_cast<int>(elsa_inner_cape_solver_ready_) +
                           static_cast<int>(anna_cape_solver_ready_));
    ImGui::EndChild();

    ImGui::Spacing();
    ImGui::BeginChild("pipeline_card", ImVec2(0.0f, 188.0f), true);
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "PIPELINE");
    ImGui::Separator();
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "●");
    ImGui::SameLine();
    ImGui::Text("Character");
    ImGui::SameLine(155.0f);
    ImGui::Text("ONLINE");
    ImGui::TextColored(ImVec4(0.98f, 0.72f, 0.35f, 1.0f), "●");
    ImGui::SameLine();
    ImGui::Text("Wind preview");
    ImGui::SameLine(155.0f);
    ImGui::Text("LIVE");
    ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.80f, 1.0f), "●");
    ImGui::SameLine();
    ImGui::Text("PD solver");
    ImGui::SameLine(155.0f);
    ImGui::Text("LIVE");
    ImGui::TextColored(ImVec4(0.55f, 0.60f, 0.70f, 1.0f), "●");
    ImGui::SameLine();
    ImGui::Text("Collisions");
    ImGui::SameLine(155.0f);
    ImGui::Text("ON");
    ImGui::EndChild();

    ImGui::Spacing();
    ImGui::End();
}

void Application::drawTransportBar()
{
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration |
                                   ImGuiWindowFlags_NoMove |
                                   ImGuiWindowFlags_NoSavedSettings;
    const float width = ImGui::GetIO().DisplaySize.x - 36.0f;
    const float y = ImGui::GetIO().DisplaySize.y - 68.0f;
    ImGui::SetNextWindowPos(ImVec2(18.0f, y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(width, 50.0f), ImGuiCond_Always);
    ImGui::Begin("##transport_bar", nullptr, flags);

    ImGui::TextColored(ImGui::GetStyleColorVec4(storm_running_ ? ImGuiCol_CheckMark : ImGuiCol_TextDisabled), "●");
    ImGui::SameLine();
    ImGui::Text("%s", storm_running_ ? "WIND RUNNING" : "WIND PAUSED");
    ImGui::SameLine();
    ImGui::TextDisabled("SCENARIO PREVIEW");
    ImGui::SameLine(245.0f);
    ImGui::TextDisabled("TIMELINE");
    ImGui::SameLine();
    const float progress = static_cast<float>(std::fmod(storm_time_, 10.0) / 10.0);
    ImGui::ProgressBar(progress, ImVec2(240.0f, 8.0f), "");
    ImGui::SameLine();
    ImGui::TextDisabled("%.2f s", storm_time_);
    ImGui::SameLine(width - 120.0f);
    if (ImGui::Button(storm_running_ ? "PAUSE" : "PLAY"))
        storm_running_ = !storm_running_;
    ImGui::SameLine();
    if (ImGui::Button("RESET VIEW"))
        resetCamera();

    ImGui::End();
}

}
