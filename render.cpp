#include <SFML/Graphics.hpp> // GRAPHICS USER INTERFACE
#include "Eigen/Dense" // LINEAR ALGEBRA

// STANDARD
#include <iostream>
#include <vector>
#include <thread>
#include <fstream>
#include <sstream>

#define PI 3.14159265

using namespace std;

class Camera {
public:
    Eigen::Vector3d position {0, 0, 1000};
    double fovy = PI / 4;
    double fovx = PI / 4;

    Camera() {} 
};

class Plane {
public:
    vector<Eigen::Vector4d> w_vertices; // world
    vector<Eigen::Vector3d> s_vertices; // screen
    sf::Color color;

    Plane(vector<Eigen::Vector4d> w_vertices) : w_vertices(w_vertices) {};
};

class Model {
public:
    string file;
    vector<Plane> data;
    Camera* camera;
    sf::RenderWindow* window;
    Eigen::Vector3d position{0, 0, 0};
    Eigen::Vector3d rotation{0, 0, 0};
    Eigen::Vector3d anchor;

    Model(string file, sf::RenderWindow* window, Camera* camera) : file(file), window(window), camera(camera){
        load();
        locate();
    }

    void draw() {
        warp();
        std::sort(data.begin(), data.end(), [] (Plane& obj1, Plane& obj2) {
            double z1 = std::numeric_limits<double>::lowest();
            double z2 = std::numeric_limits<double>::lowest();
            for (Eigen::Vector4d& vertex : obj1.w_vertices) {
                if (vertex[2] > z1) {
                    z1 = vertex[2];
                }
            }
            for (Eigen::Vector4d& vertex : obj2.w_vertices) {
                if (vertex[2] > z2) {
                    z2 = vertex[2];
                }
            }
            return z1 < z2;
        }); // sort based on the maximum of the 3rd component of vectors
        
        sf::Vector2u size = (*window).getSize();
        for (Plane& plane : data) {
            sf::VertexArray outline(sf::LineStrip, plane.s_vertices.size());
            for (int i = 0; i < plane.s_vertices.size(); i++) {
                sf::Vector2f vertex(
                    static_cast<float>(plane.s_vertices[i][0] * size.x + size.x / 2),
                    static_cast<float>(-plane.s_vertices[i][1] * size.y + size.y / 2)
                );
                outline[i].position = vertex;
                outline[i].color = sf::Color::Black; // Color
            }
            (*window).draw(outline);
        }
    }

private:
    const double A = 1 / (std::atanf(0.5 * (*camera).fovx));
    const double B = 1 / (std::atanf(0.5 * (*camera).fovy));
    const double f = 1000.0; // far
    const double n = 0; // near
    const double C = - (f + n) / (f - n);
    const double D = (-2 * n * f) / (f - n);
    Eigen::Matrix4d PTM;

    string type(const std::string& filePath) {
        std::ifstream file(filePath, std::ios::binary);
        if (!file) {
            throw std::runtime_error("Unreadable File");
        }

        char header[80] = {0};
        file.read(header, 80);

        if (std::strncmp(header, "solid", 5) == 0) {
            std::string line;
            while (std::getline(file, line)) {
                if (line.find("facet") != std::string::npos) {
                    file.close();
                    return "ascii";
                }
            }
        }

        return "binary";
    }

    vector<Plane> ASCII(string path) { // load ASCII stl
        vector<Plane> planes;
        ifstream file(path);

        if (!file.is_open()) {
            throw runtime_error("ASCII Failed");
        }

        string line;
        while (std::getline(file, line)) {
            stringstream stream(line);
            string token;
            stream >> token;

            if (token == "facet") {
                vector<Eigen::Vector4d> plane;
                getline(file, line);  // skip "outer loop"
                for (int i = 0; i < 3; ++i) {
                    getline(file, line);
                    stringstream stream(line);
                    Eigen::Vector4d vertex;
                    
                    stream >> token >> vertex[0] >> vertex[1] >> vertex[2];
                    vertex[3] = 1;
                    
                    plane.push_back(vertex);
                }
                getline(file, line);  // skip "endloop"
                getline(file, line);  // skip "endfacet"
                planes.push_back(Plane(plane));
            }
        }
        file.close();
        return planes;
    }

    std::vector<Plane> Binary(const std::string& path) {
        std::vector<Plane> planes;
        std::ifstream file(path, std::ios::binary);

        if (!file.is_open()) {
            throw std::runtime_error("Binary Failed");
        }

        file.ignore(80);

        uint32_t numTriangles;
        file.read(reinterpret_cast<char*>(&numTriangles), sizeof(numTriangles));

        for (uint32_t i = 0; i < numTriangles; ++i) {
            // Skip the normal vector (3 floats, 12 bytes)
            file.ignore(3 * sizeof(float));

            // Read the three vertices of the triangle
            std::vector<Eigen::Vector4d> vertices;
            for (int j = 0; j < 3; ++j) {
                float temp[3];
                file.read(reinterpret_cast<char*>(temp), 3 * sizeof(float));
                Eigen::Vector4d vertex(temp[0], temp[1], temp[2], 1.0);
                vertices.push_back(vertex);
            }

            // Skip the 2-byte attribute byte count
            file.ignore(2);

            // Add the Plane to the vector
            planes.push_back(Plane(vertices));
        }

        file.close();
        return planes;
    }

    void load() {
        string file_type = type(file);

        if (file_type == "binary") {
            data = Binary(file);
        } else if (file_type == "ascii") {
            data = ASCII(file);
        }
    }

    void locate() {
        // AUTO ANCHOR
        Eigen::Vector3d maximum;
        Eigen::Vector3d minimum;
        maximum = Eigen::Vector3d::Constant(std::numeric_limits<double>::lowest());
        minimum = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
        for (Plane& plane : data) {
            for (Eigen::Vector4d& vertex : plane.w_vertices) {
                for (int i = 0; i < 3; ++i) {
                    if (vertex[i] > maximum[i]) {
                        maximum[i] = vertex[i];
                    }
                    if (vertex[i] < minimum[i]) {
                        minimum[i] = vertex[i];
                    }
                }
            }
        }
        anchor = (maximum + minimum) / 2;

        // AUTO CAMERA POSITION
        double margin = 2;
        (*camera).position[2] = maximum[2] +  2 * (maximum - minimum).maxCoeff() / std::atan((*camera).fovx / 2);
    }

    void thread_f(vector<Plane>* data, Eigen::Matrix4d* PTM, int start, int end) { // thread function
        for (int i = start; i < end; i++) {
            (*data)[i].s_vertices.clear(); // clear screen data

            for (Eigen::Vector4d w_vertex : (*data)[i].w_vertices) {
                // MODEL
                w_vertex = Eigen::Vector4d( // Anchor
                    w_vertex[0] - anchor[0], 
                    w_vertex[1] - anchor[1], 
                    w_vertex[2] - anchor[2], 
                    w_vertex[3]
                );

                Eigen::Matrix4d Rx, Ry, Rz; // Rotation
                Rx << 1, 0, 0, 0,
                      0, cos(rotation[0]), -sin(rotation[0]), 0,
                      0, sin(rotation[0]), cos(rotation[0]), 0,
                      0, 0, 0, 1;
                Ry << cos(rotation[1]), 0, sin(rotation[1]), 0,
                      0, 1, 0, 0,
                      -sin(rotation[1]), 0, cos(rotation[1]), 0,
                      0, 0, 0, 1;
                Rz << cos(rotation[2]), -sin(rotation[2]), 0, 0,
                      sin(rotation[2]), cos(rotation[2]), 0, 0,
                      0, 0, 1, 0,
                      0, 0, 0, 1;
                
                w_vertex = Rz * Ry * Rx * w_vertex;

                w_vertex = Eigen::Vector4d( // Position
                    w_vertex[0] + position[0], 
                    w_vertex[1] + position[1], 
                    w_vertex[2] + position[2], 
                    w_vertex[3]
                );

                // CAMERA
                w_vertex = Eigen::Vector4d( // Position
                    w_vertex[0] - (*camera).position[0], 
                    w_vertex[1] - (*camera).position[1], 
                    w_vertex[2] - (*camera).position[2], 
                    w_vertex[3]
                );

                // PERSPECTIVE WARP
                Eigen::Vector4d vertex = (*PTM) * w_vertex;
                Eigen::Vector3d s_vertex = Eigen::Vector3d{vertex[0], vertex[1], vertex[2]} / vertex[3];
                (*data)[i].s_vertices.push_back(s_vertex); // reversed
            }
        }
    }

    void warp() {
         // Perspective Transformation Matrix
        PTM << A, 0, 0, 0,
               0, B, 0, 0,
               0, 0, C, D,
               0, 0, -1, 0;

        // thread
        vector<thread> threads;

        int n_threads = std::thread::hardware_concurrency(); // number of maximum threads
        int block = (data.size() + n_threads - 1) / n_threads;
        for (int i = 0; i < data.size(); i += block) {
            threads.push_back(
                thread([this, i, block] () {
                    thread_f(&data, &PTM, i, i + block);
                })
            );
        }

        for (thread& t : threads) {
            t.join();
        } 
    }
};

class App { // APP
public:
    string file; // path to the file
    vector<int> dimension; // {width, height}
    Model* model;
    Camera* camera;
    sf::RenderWindow* window;

    App(string file, vector<int> dimension) : file(file), dimension(dimension) {
        window = new sf::RenderWindow(sf::VideoMode(dimension[0], dimension[1]), "RENDER"); // window

        camera = new Camera();
        model = new Model(file, window, camera);
        render(); // render on initialization;
    }

private:
    double angle = 0.1; // angle increment
    double zoom = 5; // zoom increment
    void render() {
        while ((*window).isOpen()) {
            sf::Event event;
            while ((*window).pollEvent(event)) { // handle events
                if (event.type == sf::Event::Closed)
                    (*window).close();
                if (event.type == sf::Event::KeyPressed) {
                    if (event.key.code == sf::Keyboard::E) {(*model).rotation[2] -= angle;}
                    if (event.key.code == sf::Keyboard::Q) {(*model).rotation[2] += angle;}
                    if (event.key.code == sf::Keyboard::W) {(*model).rotation[0] -= angle;}
                    if (event.key.code == sf::Keyboard::S) {(*model).rotation[0] += angle;}
                    if (event.key.code == sf::Keyboard::A) {(*model).rotation[1] -= angle;}
                    if (event.key.code == sf::Keyboard::D) {(*model).rotation[1] += angle;}
                    if (event.key.code == sf::Keyboard::Z) {(*camera).position[2] -= zoom;}
                    if (event.key.code == sf::Keyboard::Z) {(*camera).position[2] += zoom;}
                }
            }
            (*window).clear(sf::Color::White); // clear the page
            // UPDATE PROPERTIES FOR ANIMATION.
            (*model).draw(); // draw
            (*window).display(); // display elements
        }
    }
};

int main() {
    App("models/hand.stl", {1000, 1000}); // filename, {width, height}
}