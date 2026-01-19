#include "scene.h"
#include "volume.h"
#include "psf.h"
#include "rfimage.h"
#include "transducer.h"

#include <cmath>
#include <iostream>
#include <fstream>
#include <units/units.h>
#include <nlohmann/json.hpp>

#include "inputmanager.h"
#include <memory>
#include <chrono>

#include <filesystem>  // C++17




#include <iostream>
#include <memory>
#include <array>
#include <string>
#include <sstream>
#include <vector>
#include <nlohmann/json.hpp>  // JSON library: https://github.com/nlohmann/json
#include <cstdio>

using json = nlohmann::json;


#ifdef _WIN32
#define popen _popen
#define pclose _pclose
#endif


using namespace units::literals;
using namespace units::velocity;
using namespace units::length;
using namespace units::time;
using namespace units::angle;

constexpr meters_per_second_t speed_of_sound = 1500_m / 1_s; // [μm/μs], [m/s]
//constexpr float transducer_frequency = 4.5f; // [Mhz]
constexpr float transducer_frequency = 5.5f; // [Mhz]
constexpr millimeter_t axial_resolution = millimeter_t(1.45f / transducer_frequency); // [mm], the division can be deduced from Burger13
constexpr size_t transducer_elements = 512;
constexpr size_t samples_te = 5; //santi
constexpr radian_t transducer_amplitude = 60_deg;
constexpr centimeter_t transducer_radius = 3_cm;
constexpr centimeter_t ultrasound_depth = 15_cm; // [15cm -> μm]
constexpr microsecond_t max_travel_time = microsecond_t(ultrasound_depth / speed_of_sound); // [μs]

constexpr unsigned int resolution = 145;//145; // [μm], from Burger13
using psf_ = psf<7, 13, 7, resolution>;
using volume_ = volume<256, resolution>;
using rf_image_ = rf_image<transducer_elements, max_travel_time.to<unsigned int>(), static_cast<unsigned int>(axial_resolution.to<float>()*1000.0f/*mm->μm*/)>;
using transducer_ = transducer<transducer_elements>;




std::string run_python_script(const std::string& script_path, const std::vector<std::string>& args) {
    std::array<char, 128> buffer;
    std::string result;

    std::string python_path = "C:\\Users\\moaks\\anaconda3\\envs\\spine39\\python.exe";

    // Start building the command
    std::string command = "cmd /C \"" + python_path + " \"" + script_path + "\"";

    // Append arguments
    for (const auto& arg : args) {
        command += " \"" + arg + "\"";
    }

    command += "\""; // close the entire cmd string

    // Optional: print for debugging
    // std::cout << "COMMAND: " << command << std::endl;

    std::unique_ptr<FILE, decltype(&pclose)> pipe(popen(command.c_str(), "r"), pclose);
    if (!pipe) {
        throw std::runtime_error("Failed to run python script");
    }

    while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr) {
        result += buffer.data();
    }

    return result;
}







struct ProbePose {
    btVector3 position;
    std::array<units::angle::degree_t, 3> angles; // pitch, yaw, roll
};

int simulate(std::string  scene_file, std::string  spine_path,  std::string workingDirectory, std::string output_path, std::string partial_spine_pcd_path)
{
   
    std::string vertice_location_script_path = "../examples/vertices_number.py";


    // Example: pass multiple file paths or parameters
    std::vector<std::string> vertices_args = { spine_path};


    std::string vertices_python_output = run_python_script(vertice_location_script_path, vertices_args);
    std::cout << "Output from Python: " << vertices_python_output << std::endl;
    
    // 2. Parse the output string as JSON
    json parsed = json::parse(vertices_python_output);
    
    
    
    // std::unique_ptr<inputManager> inputManager1;

    //if (argc != 3)
    //{
    //    std::cout << "Incorrect argument list." << std::endl;
    //    return 0;
    //}


    static const volume_ texture_volume;

    const psf_ psf { transducer_frequency, 0.05f, 0.2f, 0.1f };

    rf_image_ rf_image { transducer_radius, transducer_amplitude };

    nlohmann::json json;
    {
        std::ifstream infile{ scene_file };
        if (!infile) {
            std::cerr << "Failed to open file: " << scene_file << std::endl;
            // handle error
        }
        infile >> json;  // Use extraction operator to parse JSON from file
    }


    // Create directory if it doesn't exist
    if (!std::filesystem::exists(output_path)) {
        std::filesystem::create_directories(output_path);
    }


    const auto & t_pos = json.at("transducerPosition");
    millimeter_t transducer_element_separation = transducer_amplitude.to<float>() * transducer_radius / transducer_elements;

    const auto & t_dir = json.at("transducerAngles");
    std::array<units::angle::degree_t, 3> transducer_angles = {degree_t((float)t_dir[0]), degree_t((float)t_dir[1]), degree_t((float)t_dir[2])};






    //std::vector<btVector3> path_points;
    //const auto& json_path =  json.at("probePath");

    //for (const auto& point : json_path) {
    //    path_points.emplace_back(btVector3(point[0], point[1], point[2]));
    //}

    // 3. Populate path_points
    std::vector<btVector3> path_points;
    for (const auto& point : parsed) {
        if (point.size() == 3) {
            path_points.emplace_back(btVector3(point[0], point[1], point[2]));
        }
    }




    //transducer_ transducer(transducer_frequency, transducer_radius, transducer_element_separation,
    //                       btVector3(t_pos[0], t_pos[1], t_pos[2]), transducer_angles);


    ProbePose probe_pose{
    btVector3(t_pos[0], t_pos[1], t_pos[2]),
    {
        degree_t((float)t_dir[0]),
        degree_t((float)t_dir[1]),
        degree_t((float)t_dir[2])
    }
    };


    //btVector3(-17.0, 1.2, 6.45) // liver
    //btVector3(-19.5, 1.2, -0.45) // kidney

    std::cout << max_travel_time << std::endl;


    // Write to CSV file
    std::string transf_csv_path = output_path + "/probe_transforms.csv";

    std::string label_folder_path = output_path + "/labels/";


    try
    {
        transducer_ initial_transducer(
            transducer_frequency,
            transducer_radius,
            transducer_element_separation,
            probe_pose.position,
            probe_pose.angles
        );

        

        scene scene { json,initial_transducer , workingDirectory };
        scene.step(1000.0f);

        // Create InputManager
        //inputManager1 = std::make_unique<inputManager>();
        //inputManager1->setTransducer(& transducer);

        std::chrono::time_point<std::chrono::high_resolution_clock> startTime, endTime;

        startTime = std::chrono::high_resolution_clock::now();
        endTime = std::chrono::high_resolution_clock::now();


        const unsigned int max_rows = rf_image.get_max_rows();
   
        cv::Mat label_buffer(max_rows, transducer_elements, CV_8UC1, cv::Scalar(0));


        int counter = 0;



        size_t current_segment = 0;
        float t = 0.0f; // Interpolation factor between 0 and 1
        float speed = 0.1f; // Adjust to control movement speed



        while(true)
        {
            btVector3 p0 = path_points[current_segment];
            btVector3 p1 = path_points[current_segment + 1];

            // Interpolate
            probe_pose.position = (1.0f - t) * p0 + t * p1;

            // Optionally compute direction angle based on tangent
            btVector3 dir = (p1 - p0).normalized();
            // You can compute angles here from dir if needed


            //// Example motion: move 0.1 mm per frame along Y-axis
            //probe_pose.position += btVector3(0.0f, 0.0f, -0.1f);

            std::cout << "Probe position: ("
                << probe_pose.position.x() << ", "
                << probe_pose.position.y() << ", "
                << probe_pose.position.z() << ")"
                << std::endl;


            t += speed;

            if (t >= 1.0f) {
                t = 0.0f;
                current_segment++;
            }

            if (current_segment >= path_points.size() - 1)
                break;


            btVector3 forward = (p1 - p0).normalized();



            // Add small random deviation to Y-up vector
            float epsilon = 0.1f; // Small deviation factor

            float dx = ((rand() / (float)RAND_MAX) * 2.0f - 1.0f) * epsilon; // Random in [-epsilon, epsilon]
            float dz = ((rand() / (float)RAND_MAX) * 2.0f - 1.0f) * epsilon;




            // Define default local axes (Z-forward)
            btVector3 up(dx, 1, dz);  // Choose a world "up" vector

            //// If forward and up are too close, use another up vector
            //if (std::abs(forward.dot(up)) > 0.99f) {
            //    up = btVector3(1, 0, 0);  // Switch to another up
            //}

            // Compute right and corrected up vectors
            btVector3 right = up.cross(forward).normalized();
            btVector3 correctedForward = up.cross(right);

            // Build rotation matrix: columns are right, correctedUp, forward
            btMatrix3x3 rotMatrix(
                right.x(), up.x(), correctedForward.x(),
                right.y(), up.y(), correctedForward.y(),
                right.z(), up.z(), correctedForward.z()
            );

            // Extract Euler angles from rotation matrix
            btScalar yaw, pitch, roll;
            rotMatrix.getEulerZYX(yaw, pitch, roll);

            //roll = M_PI - roll;// 0 * M_PI / 180;
            ////roll = 60 * M_PI / 180;
            ////if (roll > 45 * M_PI / 180) 
            ////{
            ////    roll = 45 * M_PI / 180;
            ////}

            //pitch = 0 * M_PI / 180;;
            //
            //yaw = -M_PI;

            // Convert to degrees and assign to probe_pose
            probe_pose.angles = {
                degree_t(roll * 180.0 / M_PI),
                degree_t(pitch * 180.0 / M_PI),
                degree_t(yaw * 180.0 / M_PI)
            };



            std::cout << "Probe angles (Pitch, Yaw, Roll): ("
                << probe_pose.angles[0] << ", "
                << probe_pose.angles[1] << ", "
                << probe_pose.angles[2] << ")"
                << std::endl;







            //btMatrix3x3 rotationMatrix;
            //rotationMatrix.setEulerZYX(-roll, pitch, yaw); // Yaw (Z), Pitch (Y), Roll (X) order

            btTransform transform(rotMatrix, probe_pose.position);

            // Get flat matrix
            btScalar flatMatrix[16];
            transform.getOpenGLMatrix(flatMatrix); // Column-major by default (OpenGL style)

            // Convert to row-major (for CSV rows), or transpose if needed
            std::vector<float> rowMatrix(16);
            for (int row = 0; row < 4; ++row) {
                for (int col = 0; col < 4; ++col) {
                    rowMatrix[row * 4 + col] = flatMatrix[col * 4 + row]; // Transpose to row-major
                }
            }




            std::ofstream csv(transf_csv_path, std::ios::app); // Append mode

            for (int i = 0; i < 16; ++i) {
                csv << rowMatrix[i];
                if (i != 15) csv << ",";
            }
            csv << "\n";

            csv.close();









            //// Optional: slowly sweep the angle
            //probe_pose.angles[1] += degree_t(0.1f); // change yaw slightly


            // Calculate time elapsed from last loop
            float timeElapsed = std::chrono::duration_cast<std::chrono::milliseconds>
                                                    (endTime-startTime).count();
            startTime = std::chrono::high_resolution_clock::now();

            // Update Input
            //inputManager1->update(timeElapsed);

            rf_image.clear();


            // 🎯 Rebuild transducer from updated pose
            transducer_ transducer(
                transducer_frequency,
                transducer_radius,
                transducer_element_separation,
                probe_pose.position,
                probe_pose.angles
            );

            auto rays = scene.cast_rays<samples_te,transducer_elements>(transducer); 


            //std::vector<std::vector<uint8_t>> label_image(samples_te, std::vector<uint8_t>(transducer_elements, 0)); //###################################



            for (unsigned int ray_i = 0; ray_i < rays.size(); ray_i++)
            {
                const auto & ray = rays[ray_i];
                for (unsigned int sample_i = 0; sample_i < samples_te; sample_i++)
                {
                    const auto & sample = ray[sample_i];
                    for (auto & segment : sample)
                    {









                        const auto starting_micros = rf_image.micros_traveled(segment.distance_traveled /*mm -> μm*/);
                        const auto distance = scene.distance(segment.from, segment.to); // [mm]
                        auto steps = (unsigned int)(distance / axial_resolution);
                        const auto delta_step = axial_resolution.to<float>() * segment.direction;
                        const auto time_step = rf_image.micros_traveled(axial_resolution); // [μs]

                        auto point = segment.from;
                        auto time_elapsed = starting_micros;
                        auto intensity = segment.initial_intensity;



                        int row = static_cast<int>(
                            (time_elapsed / (rf_image.get_dt())).to<float>()
                            );




                        if (row < max_rows && segment.hit_object != nullptr &&
                            label_buffer.at<uint8_t>(row, ray_i) == 0)
                        {
                            label_buffer.at<uint8_t>(row, ray_i) =
                                static_cast<uint8_t>(segment.hit_object->label_id);
                        }








                        for (unsigned int step = 0; step < steps && time_elapsed < max_travel_time; step++)
                        {
                            float scattering = texture_volume.get_scattering(segment.media.mu1, segment.media.mu0, segment.media.sigma, point.x(), point.y(), point.z());

                            rf_image.add_echo(ray_i, intensity * scattering, time_elapsed);

                            // Step forward through the segment, decreasing intensity using Beer-Lambert's law
                            point += delta_step;
                            time_elapsed = time_elapsed + time_step;

                            constexpr auto k = 1.0f;
                            intensity *= std::exp(-segment.attenuation * axial_resolution.to<float>()*0.01f * transducer_frequency * k);





                            // ✅ Per-pixel label assignment
                            int row = static_cast<int>(
                                (time_elapsed / rf_image.get_dt()).to<float>()
                                );
                            //if (row < max_rows && segment.hit_object != nullptr &&
                            //    label_buffer.at<uint8_t>(row, ray_i) == 0)
                            //{
                            //    label_buffer.at<uint8_t>(row, ray_i) =
                            //        static_cast<uint8_t>(segment.hit_object->label_id);
                            //}

                            // March forward
                            point += delta_step;
                            time_elapsed = time_elapsed + time_step;
                            intensity *= std::exp(-segment.attenuation * axial_resolution.to<float>() * 0.01f * transducer_frequency);








                        }

                        // Add reflection term, i.e. intensity directly reflected back to the transducer. See Burger13, Eq. 10.
                        rf_image.add_echo(ray_i, (segment.reflected_intensity)/samples_te, starting_micros + time_step * (steps-1));

                    }
                }

            }

           rf_image.convolve(psf);
           rf_image.envelope();
           rf_image.postprocess();

           std::string output_image_path = output_path + "/images/";

           rf_image.show(counter, output_image_path);




           cv::Mat label_image = scene.generate_bone_label_image(
               transducer,
               rf_image.get_max_rows(),
               axial_resolution.to<float>(),// * 1000.0f, // mm 
               ultrasound_depth.to<float>() * 10000.0f // mm
           );


           cv::Mat label_image_f;
           label_image.convertTo(label_image_f, CV_32FC1);


           cv::Mat label_fan;
           cv::remap(label_image_f, label_fan, rf_image.get_map_y(), rf_image.get_map_x(), cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));

           // Optional: Save or display

           
           
           // Create directory if it doesn't exist
           if (!std::filesystem::exists(label_folder_path)) {
               std::filesystem::create_directories(label_folder_path);
           }



           cv::imwrite(label_folder_path + "label_image_" + std::to_string(counter) + ".png", label_fan);


           cv::Mat label_fan_u8;
           label_fan.convertTo(label_fan_u8, CV_8UC1);

           cv::Mat label_fan_color;
           cv::applyColorMap(label_fan_u8 * 20, label_fan_color, cv::COLORMAP_JET); // scale if needed

           //// Optional: Show or save
           cv::imshow("Label Image", label_fan_color);
           cv::waitKey(1);


           //cv::Mat converted_label;
           //cv::remap(label_buffer, converted_label,
           //    rf_image.get_map_y(), rf_image.get_map_x(),
           //    cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));

           //cv::imwrite("label_image_full_scan_converted.png", converted_label);


           ////// Optional: Save or display
           ////cv::imwrite("label_image_scan_converted.png", converted_label);


           //cv::imshow("Converted Label", converted_label);
           //cv::waitKey(1);






            endTime = std::chrono::high_resolution_clock::now();

            counter++;
        }


        std::string pcd_generation_script_path = "../examples/generate_labeled_pcd.py";

        // Example: pass multiple file paths or parameters
        std::vector<std::string> pcd_generation_args = { label_folder_path, transf_csv_path, partial_spine_pcd_path};


        std::string pcd_output = run_python_script(pcd_generation_script_path, pcd_generation_args);
        std::cout << "Output from pcd_generation_script Python: " << pcd_output << std::endl;


    }
    catch (const std::exception & ex)
    {
        std::cout << "The program found an error and will terminate.\n"
                  << "Reason:\n"
                  << ex.what() << std::endl;
    }


    return 0;

}



int main() {

    const std::string basePath = "C:\\Users\\moaks\\OneDrive\\Documents\\Bitbucket\\spine_model\\code\\output_meshes_test\\";
    const int numFiles = 176;  // from 0000 to 0119

    std::string scene_file = "..\\examples\\verse2020\\SSM_Vertebraes_0000.scene";  
    std::string output_path = "../examples/verse2020/ultrasound/test/";








    for (int i = 120; i < numFiles; ++i) {


        // Format number with 4 digits, e.g., 0000, 0001, ..., 0119
        std::ostringstream oss;
        oss << std::setw(4) << std::setfill('0') << i;
        std::string indexStr = oss.str();

        // Construct file path and folder name
        std::string spine_path = basePath + "frame_" + indexStr + ".obj";
        std::string workingDirectory = basePath + "Vertebraes_" + indexStr + "\\";  // use \\ for Windows
        std::string output_folder = output_path + "SSM_" + indexStr + "\\";  // use \\ for Windows


        std::string partial_spine_pcd_path = output_path + "/partial_spine_pcd_test/pcd_image_" + indexStr + ".txt";


        // Example usage
        std::cout << "spine_path:  " << spine_path << std::endl;
        std::cout << "Vertebrae_Folder:" << workingDirectory << std::endl;
        std::cout << "output_folder:" << output_folder << std::endl;

        simulate(scene_file, spine_path, workingDirectory, output_folder, partial_spine_pcd_path);
    }
    return 0;
}