#include <boost/json/src.hpp>

import std;
import cli11;
import worldforge;
import worldforge.cli.json;
import worldforge.cli.provenance;
import worldforge.cli.commands;

using namespace wf::cli;

int main(int argc, char** argv) {
    CLI::App app{"WorldForge — observation-aware SLAM-to-Simulation Compiler", "wf"};
    app.require_subcommand(1, 1);
    std::string input, output;
    Input in;
    wf::EvidenceParams params;
    std::optional<float> ceiling;
    int status = 0;
    auto* reconstruct_cmd = app.add_subcommand("reconstruct", "Build a scene from RTAB-Map observations");
    reconstruct_cmd->add_option("database", input)->required();
    reconstruct_cmd->add_option("output", output)->required();
    reconstruct_cmd->add_option("--voxel", params.voxel_size, "Finest voxel size in metres")
        ->check(CLI::PositiveNumber)
        ->capture_default_str();
    reconstruct_cmd->add_option("--depth-noise", params.depth_noise)
        ->check(CLI::NonNegativeNumber)
        ->capture_default_str();
    reconstruct_cmd->add_option("--max-depth", params.max_depth)->check(CLI::PositiveNumber);
    reconstruct_cmd->add_option("--add", in.databases, "Another recording; repeatable")->allow_extra_args(false);
    reconstruct_cmd->add_option("--depth-scale", in.depth_scale)
        ->delimiter(',')
        ->allow_extra_args(false)
        ->check(CLI::PositiveNumber);
    reconstruct_cmd->add_flag("--aligned", in.aligned);
    reconstruct_cmd->add_option("--source-config", in.source_config);
    reconstruct_cmd->add_option("ceiling_m,--ceiling", ceiling);
    bool no_cache = false;
    reconstruct_cmd->add_flag("--no-cache", no_cache, "Skip the fusion cache");
    reconstruct_cmd->add_option("-j,--jobs", wf::max_threads, "Threads to use; fewer also need less memory")
        ->check(CLI::Range(1, 1024))
        ->capture_default_str();
    reconstruct_cmd->callback([&] {
        if ((ceiling && !std::isfinite(*ceiling)) || !std::isfinite(params.voxel_size) ||
            !std::isfinite(params.depth_noise) ||
            std::ranges::any_of(in.depth_scale, [](float x) { return !std::isfinite(x); }))
            throw CLI::ValidationError("observation", "resolution, noise, scale and ceiling must be finite");
        in.databases.insert(in.databases.begin(), input);
        status = reconstruct(in, output, ceiling, params, !no_cache);
    });
    auto* inspect = app.add_subcommand("inspect", "Inspect recording metadata or a saved WorldForge USD");
    inspect->add_option("input", input)->required();
    bool deep = false;
    inspect->add_flag("--deep", deep, "Decode RGB-D observations");
    std::vector<float> region;
    inspect->add_option("--region", region, "World bounds xmin,ymin,zmin,xmax,ymax,zmax")->delimiter(',')->expected(6);
    inspect->callback([&] {
        const auto path = std::filesystem::path(input);
        Object report;
        if (path.extension() == ".db") {
            if (!region.empty()) throw CLI::ValidationError("--region", "requires USD");
            auto db = wf::ingest::RtabmapDb::open(input);
            if (!db) throw std::runtime_error(db.error());
            report = describe_recording(*db, input, deep);
        } else {
            if (deep) throw CLI::ValidationError("--deep", "requires DB");
            wf::Region r;
            if (!region.empty()) {
                std::array<float, 6> values;
                std::copy(region.begin(), region.end(), values.begin());
                for (int i = 0; i < 3; ++i)
                    if (!std::isfinite(values[i]) || !std::isfinite(values[i + 3]) || values[i] > values[i + 3])
                        throw CLI::ValidationError("--region", "invalid bounds");
                r = values;
            }
            report = describe_scene(wf::read_usd(input), r);
        }
        std::println("{}", boost::json::serialize(report));
    });
    auto* preview_cmd =
        app.add_subcommand("preview", "Render repeatable RGB, geometry, depth, evidence, normals and collision views");
    preview_cmd->add_option("scene", input)->required();
    preview_cmd->add_option("output", output)->required();
    int width = 0;
    float range = 10;
    std::string views_file;
    std::vector<float> eye, target;
    preview_cmd->add_option("--width", width)->check(CLI::Range(16, 2048));
    auto* depth_option = preview_cmd->add_option("--depth-max", range)->check(CLI::PositiveNumber);
    preview_cmd->add_option("--views", views_file, "Reuse a preview's views.json");
    preview_cmd->add_option("--eye", eye)->delimiter(',')->expected(3);
    preview_cmd->add_option("--target", target)->delimiter(',')->expected(3);
    auto chosen_views = [&](const wf::SavedScene& a) {
        if (!views_file.empty()) {
            std::vector<wf::View> views;
            auto j = load_json(views_file);
            for (const auto& v : j.as_object().at("views").as_array()) views.push_back(camera_json(v));
            if (views.empty()) throw std::runtime_error("no views in manifest");
            return views;
        }
        return views_for(a);
    };
    auto resize = [&](std::vector<wf::View>& views) {
        for (auto& v : views) v.intrinsics = wf::resized(v.intrinsics, width);
    };
    preview_cmd->callback([&] {
        if (eye.empty() != target.empty() || (!eye.empty() && !views_file.empty()) || !std::isfinite(range))
            throw CLI::ValidationError("camera", "supply eye and target together, or a view manifest");
        auto a = wf::read_usd(input);
        auto views = chosen_views(a);
        if (!width && views_file.empty()) width = 640;
        if (!views_file.empty() && !depth_option->count()) {
            const auto manifest = load_json(views_file);
            if (auto* d = manifest.as_object().if_contains("depth_max_m")) range = real(*d);
            if (!(range > 0)) throw CLI::ValidationError("--depth-max", "must be positive");
        }
        if (!eye.empty())
            views = {wf::look_at({eye[0], eye[1], eye[2]}, {target[0], target[1], target[2]}, width, width * 3 / 4)};
        resize(views);
        std::println("{}", boost::json::serialize(preview(a, output, views, range)));
    });
    auto* residual_cmd = app.add_subcommand("residual", "Evaluate a saved USD against depth observations");
    residual_cmd->add_option("scene", input)->required();
    int every = 10;
    Input external;
    residual_cmd->add_option("--every", every)->check(CLI::PositiveNumber)->capture_default_str();
    residual_cmd->add_option("--reference", external.databases, "External recording; repeatable")
        ->allow_extra_args(false);
    residual_cmd->add_flag("--aligned", external.aligned);
    residual_cmd->add_option("--source-config", external.source_config,
                             "External reference camera calibration and poses");
    residual_cmd->add_option("--depth-scale", external.depth_scale)
        ->delimiter(',')
        ->allow_extra_args(false)
        ->check(CLI::PositiveNumber);
    residual_cmd->callback([&] {
        auto a = wf::read_usd(input);
        const auto p = provenance(a.scene);
        const bool reference = !external.databases.empty();
        if (p.empty()) throw std::runtime_error("USD has no reconstruction provenance");
        const auto model = parameters(p.at("parameters").as_object());
        if (!reference && (!external.source_config.empty() || !external.depth_scale.empty() || external.aligned))
            throw CLI::ValidationError("reference", "external reference options require --reference");
        if (reference && !external.aligned)
            throw std::runtime_error("external observations must be in the USD frame (--aligned)");
        auto observations = reference ? open_recordings(external.databases) : recorded_observations(p);
        if (!observations) throw std::runtime_error(observations.error());
        if (reference) configure_observations(*observations, external, model);
        std::println("{}", boost::json::serialize(evaluate(a, *observations, model, every, reference)));
    });
    auto* compare_cmd = app.add_subcommand("compare", "Compare two USD scenes from the same viewpoint and frame");
    compare_cmd->add_option("baseline", input)->required();
    compare_cmd->add_option("candidate", output)->required();
    compare_cmd->add_option("--width", width)->check(CLI::Range(16, 2048));
    compare_cmd->add_option("--views", views_file);
    float tolerance = .05f;
    compare_cmd->add_option("--tolerance", tolerance)->check(CLI::PositiveNumber);
    bool same_frame = false;
    std::string comparison_dir;
    compare_cmd->add_option("--output", comparison_dir, "Write shared-view difference images and previews");
    compare_cmd->add_flag("--same-frame", same_frame, "Confirm common coordinate frame when provenance differs");
    compare_cmd->callback([&] {
        if (!std::isfinite(tolerance)) throw CLI::ValidationError("--tolerance", "must be finite");
        auto a = wf::read_usd(input), b = wf::read_usd(output);
        auto p = provenance(a.scene), q = provenance(b.scene);
        if (!same_frame && (!p.if_contains("frame_sha256") || !q.if_contains("frame_sha256") ||
                            p.at("frame_sha256") != q.at("frame_sha256")))
            throw std::runtime_error("scene frames are unconfirmed; supply --same-frame");
        auto views = chosen_views(a);
        if (!width && views_file.empty()) width = 640;
        resize(views);
        auto report = depth_compare(a, b, views, tolerance, comparison_dir);
        if (!comparison_dir.empty()) {
            const auto dir = std::filesystem::path(comparison_dir);
            preview(a, dir / "baseline", views, range);
            preview(b, dir / "candidate", views, range);
            save_json(dir / "compare.json", report);
        }
        std::println("{}", boost::json::serialize(report));
    });
    try {
        app.parse(argc, argv);
        return status;
    } catch (const CLI::ParseError& e) {
        return app.exit(e) == 0 ? 0 : 2;
    } catch (const std::exception& e) {
        std::println(std::cerr, "wf: {}", e.what());
        return 1;
    }
}
