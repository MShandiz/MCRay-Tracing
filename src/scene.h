#ifndef SCENE_H
#define SCENE_H

#include "btBulletDynamicsCommon.h"

#include "ray.h"
#include "mesh.h"
#include "transducer.h"

#include <ctime>
#include <memory>
#include <unordered_map>
#include <array>
#include <vector>

#include <nlohmann/json.hpp>
#include <units/units.h>

#include <opencv2/opencv.hpp>
#include <opencv2/highgui/highgui.hpp>


template <typename T>
T clamp(const T& value, const T& low, const T& high) {
    return std::min(std::max(value, low), high);
}


//for (const auto& [obj, hits] : hit_map)


class scene
{
    using transducer_ = transducer<512>;

public:
    explicit scene(const nlohmann::json & config, transducer_ & transducer, std::string working_dir);
    ~scene();

    void init();

    template<unsigned int sample_count,unsigned int ray_count>
    std::array<std::array<std::vector<ray_physics::segment>,sample_count>, ray_count>cast_rays(transducer_ & transducer);

    void step(float delta_time);

    units::length::millimeter_t distance(const btVector3 & from, const btVector3 & to) const;

    //void setTransducer (transducer_  transducer);


    cv::Mat generate_label_image(
        const transducer_& transducer,
        unsigned int max_rows,
        float axial_step_microns,
        float depth_mm  // <-- New parameter
    ) const;

    cv::Mat generate_bone_label_image(
        const transducer_& transducer,
        unsigned int max_rows,
        float axial_step_microns,
        float depth_mm  // <-- New parameter
    ) const;

    cv::Mat scene::convert_label_to_fan_image(
        const cv::Mat& label_image,
        const transducer_& transducer,
        float axial_step_microns,
        float scaling
    ) const;


protected:
    std::string working_dir_;

    std::unordered_map<std::string, material> materials;
    std::string starting_material;

    std::vector<mesh> meshes;

    transducer_ & transducer;

    const float intensity_epsilon { 1e-8 };
    const float initial_intensity { 1.0f };

    std::array<float,3> spacing;
    std::array<float,3> origin;
    float scaling;

    void parse_config(const nlohmann::json & config, std::string working_dir);

    void create_empty_world();
    void destroy_world();

    units::length::millimeter_t distance_in_mm(const btVector3 & v1, const btVector3 & v2) const;
    btVector3 enlarge(const btVector3 & versor, float mm) const;

    class btRigidBody * add_rigidbody_from_obj(const std::string & fileName, std::array<float, 3> deltas, float scaling);

    btAlignedObjectArray<btCollisionShape*>	m_collisionShapes;
    std::unique_ptr<btBroadphaseInterface> m_broadphase;
    std::unique_ptr<btCollisionDispatcher> m_dispatcher;
    std::unique_ptr<btConstraintSolver> m_solver;
    std::unique_ptr<btDefaultCollisionConfiguration> m_collisionConfiguration;
    std::unique_ptr<btDiscreteDynamicsWorld> m_dynamicsWorld;

    btVector3 transducer_pos;
    std::array<units::angle::degree_t, 3> transducer_dir;

    clock_t frame_start;
};

#endif // SCENE_H
