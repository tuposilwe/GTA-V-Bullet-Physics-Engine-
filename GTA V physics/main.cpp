#include <iostream>
#include <vector>
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <btBulletDynamicsCommon.h>

// Window dimensions
const unsigned int SCR_WIDTH = 800;
const unsigned int SCR_HEIGHT = 600;

// Camera
glm::vec3 cameraPos = glm::vec3(0.0f, 2.0f, 8.0f);
glm::vec3 cameraFront = glm::vec3(0.0f, 0.0f, -1.0f);
glm::vec3 cameraUp = glm::vec3(0.0f, 1.0f, 0.0f);

// Timing
float deltaTime = 0.0f;
float lastFrame = 0.0f;

// Simple physics world management
struct PhysicsWorld {
    btDefaultCollisionConfiguration* collisionConfig;
    btCollisionDispatcher* dispatcher;
    btBroadphaseInterface* broadphase;
    btSequentialImpulseConstraintSolver* solver;
    btDiscreteDynamicsWorld* dynamicsWorld;

    btRigidBody* groundBody;
    btRigidBody* cubeBody;

    bool initialized;

    PhysicsWorld() : collisionConfig(nullptr), dispatcher(nullptr), broadphase(nullptr),
        solver(nullptr), dynamicsWorld(nullptr), groundBody(nullptr),
        cubeBody(nullptr), initialized(false) {
    }

    bool init() {
        std::cout << "Initializing Bullet Physics..." << std::endl;

        try {
            // 1. Collision configuration
            collisionConfig = new btDefaultCollisionConfiguration();
            if (!collisionConfig) throw std::runtime_error("Failed to create collision configuration");

            // 2. Dispatcher
            dispatcher = new btCollisionDispatcher(collisionConfig);
            if (!dispatcher) throw std::runtime_error("Failed to create dispatcher");

            // 3. Broadphase
            broadphase = new btDbvtBroadphase();
            if (!broadphase) throw std::runtime_error("Failed to create broadphase");

            // 4. Constraint solver
            solver = new btSequentialImpulseConstraintSolver();
            if (!solver) throw std::runtime_error("Failed to create solver");

            // 5. Dynamics world
            dynamicsWorld = new btDiscreteDynamicsWorld(dispatcher, broadphase, solver, collisionConfig);
            if (!dynamicsWorld) throw std::runtime_error("Failed to create dynamics world");

            dynamicsWorld->setGravity(btVector3(0, -9.81, 0));

            // Create ground
            createGround();

            // Create cube
            createCube();

            initialized = true;
            std::cout << "Bullet Physics initialized successfully!" << std::endl;
            return true;
        }
        catch (const std::exception& e) {
            std::cout << "Error initializing physics: " << e.what() << std::endl;
            cleanup();
            return false;
        }
    }

    void createGround() {
        btCollisionShape* groundShape = new btStaticPlaneShape(btVector3(0, 1, 0), 0);
        btDefaultMotionState* groundMotionState = new btDefaultMotionState(
            btTransform(btQuaternion(0, 0, 0, 1), btVector3(0, 0, 0)));

        btRigidBody::btRigidBodyConstructionInfo groundCI(0, groundMotionState, groundShape, btVector3(0, 0, 0));
        groundBody = new btRigidBody(groundCI);
        dynamicsWorld->addRigidBody(groundBody);
    }

    void createCube() {
        btCollisionShape* cubeShape = new btBoxShape(btVector3(0.5, 0.5, 0.5));
        btDefaultMotionState* cubeMotionState = new btDefaultMotionState(
            btTransform(btQuaternion(0, 0, 0, 1), btVector3(0, 5, 0)));

        btScalar mass = 1.0f;
        btVector3 cubeInertia(0, 0, 0);
        cubeShape->calculateLocalInertia(mass, cubeInertia);

        btRigidBody::btRigidBodyConstructionInfo cubeCI(mass, cubeMotionState, cubeShape, cubeInertia);
        cubeBody = new btRigidBody(cubeCI);
        cubeBody->setRestitution(0.5f);

        dynamicsWorld->addRigidBody(cubeBody);
    }

    void stepSimulation(float dt) {
        if (initialized && dynamicsWorld) {
            dynamicsWorld->stepSimulation(dt, 10);
        }
    }

    glm::mat4 getCubeTransform() {
        if (!initialized || !cubeBody) {
            return glm::mat4(1.0f);
        }

        btTransform transform;
        if (cubeBody->getMotionState()) {
            cubeBody->getMotionState()->getWorldTransform(transform);
        }
        else {
            transform = cubeBody->getWorldTransform();
        }

        float matrix[16];
        transform.getOpenGLMatrix(matrix);
        return glm::make_mat4(matrix);
    }

    void resetCube() {
        if (initialized && cubeBody) {
            btTransform transform;
            transform.setIdentity();
            transform.setOrigin(btVector3(0, 5, 0));

            if (cubeBody->getMotionState()) {
                cubeBody->getMotionState()->setWorldTransform(transform);
            }
            cubeBody->setWorldTransform(transform);
            cubeBody->setLinearVelocity(btVector3(0, 0, 0));
            cubeBody->setAngularVelocity(btVector3(0, 0, 0));
        }
    }

    void cleanup() {
        std::cout << "Cleaning up physics..." << std::endl;

        // Remove rigid bodies from world
        if (dynamicsWorld) {
            if (cubeBody) {
                dynamicsWorld->removeRigidBody(cubeBody);
            }
            if (groundBody) {
                dynamicsWorld->removeRigidBody(groundBody);
            }
        }

        // Delete rigid bodies (this will also delete their motion states and shapes)
        if (cubeBody) {
            delete cubeBody;
            cubeBody = nullptr;
        }
        if (groundBody) {
            delete groundBody;
            groundBody = nullptr;
        }

        // Delete dynamics world and components
        if (dynamicsWorld) {
            delete dynamicsWorld;
            dynamicsWorld = nullptr;
        }
        if (solver) {
            delete solver;
            solver = nullptr;
        }
        if (broadphase) {
            delete broadphase;
            broadphase = nullptr;
        }
        if (dispatcher) {
            delete dispatcher;
            dispatcher = nullptr;
        }
        if (collisionConfig) {
            delete collisionConfig;
            collisionConfig = nullptr;
        }

        initialized = false;
        std::cout << "Physics cleanup completed!" << std::endl;
    }

    ~PhysicsWorld() {
        cleanup();
    }
};

PhysicsWorld physicsWorld;

// Vertex shader source
const char* vertexShaderSource = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;

out vec3 ourColor;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

void main()
{
    gl_Position = projection * view * model * vec4(aPos, 1.0);
    ourColor = aColor;
}
)";

// Fragment shader source
const char* fragmentShaderSource = R"(
#version 330 core
out vec4 FragColor;
in vec3 ourColor;

void main()
{
    FragColor = vec4(ourColor, 1.0);
}
)";

// Cube vertices with colors
float vertices[] = {
    // positions         // colors
    -0.5f, -0.5f, -0.5f,  1.0f, 0.0f, 0.0f,
     0.5f, -0.5f, -0.5f,  1.0f, 0.0f, 0.0f,
     0.5f,  0.5f, -0.5f,  1.0f, 0.0f, 0.0f,
     0.5f,  0.5f, -0.5f,  1.0f, 0.0f, 0.0f,
    -0.5f,  0.5f, -0.5f,  1.0f, 0.0f, 0.0f,
    -0.5f, -0.5f, -0.5f,  1.0f, 0.0f, 0.0f,

    -0.5f, -0.5f,  0.5f,  0.0f, 1.0f, 0.0f,
     0.5f, -0.5f,  0.5f,  0.0f, 1.0f, 0.0f,
     0.5f,  0.5f,  0.5f,  0.0f, 1.0f, 0.0f,
     0.5f,  0.5f,  0.5f,  0.0f, 1.0f, 0.0f,
    -0.5f,  0.5f,  0.5f,  0.0f, 1.0f, 0.0f,
    -0.5f, -0.5f,  0.5f,  0.0f, 1.0f, 0.0f,

    -0.5f,  0.5f,  0.5f,  0.0f, 0.0f, 1.0f,
    -0.5f,  0.5f, -0.5f,  0.0f, 0.0f, 1.0f,
    -0.5f, -0.5f, -0.5f,  0.0f, 0.0f, 1.0f,
    -0.5f, -0.5f, -0.5f,  0.0f, 0.0f, 1.0f,
    -0.5f, -0.5f,  0.5f,  0.0f, 0.0f, 1.0f,
    -0.5f,  0.5f,  0.5f,  0.0f, 0.0f, 1.0f,

     0.5f,  0.5f,  0.5f,  1.0f, 1.0f, 0.0f,
     0.5f,  0.5f, -0.5f,  1.0f, 1.0f, 0.0f,
     0.5f, -0.5f, -0.5f,  1.0f, 1.0f, 0.0f,
     0.5f, -0.5f, -0.5f,  1.0f, 1.0f, 0.0f,
     0.5f, -0.5f,  0.5f,  1.0f, 1.0f, 0.0f,
     0.5f,  0.5f,  0.5f,  1.0f, 1.0f, 0.0f,

    -0.5f, -0.5f, -0.5f,  1.0f, 0.0f, 1.0f,
     0.5f, -0.5f, -0.5f,  1.0f, 0.0f, 1.0f,
     0.5f, -0.5f,  0.5f,  1.0f, 0.0f, 1.0f,
     0.5f, -0.5f,  0.5f,  1.0f, 0.0f, 1.0f,
    -0.5f, -0.5f,  0.5f,  1.0f, 0.0f, 1.0f,
    -0.5f, -0.5f, -0.5f,  1.0f, 0.0f, 1.0f,

    -0.5f,  0.5f, -0.5f,  0.0f, 1.0f, 1.0f,
     0.5f,  0.5f, -0.5f,  0.0f, 1.0f, 1.0f,
     0.5f,  0.5f,  0.5f,  0.0f, 1.0f, 1.0f,
     0.5f,  0.5f,  0.5f,  0.0f, 1.0f, 1.0f,
    -0.5f,  0.5f,  0.5f,  0.0f, 1.0f, 1.0f,
    -0.5f,  0.5f, -0.5f,  0.0f, 1.0f, 1.0f
};

void framebuffer_size_callback(GLFWwindow* window, int width, int height) {
    glViewport(0, 0, width, height);
}

void processInput(GLFWwindow* window) {
    if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
        glfwSetWindowShouldClose(window, true);

    float cameraSpeed = 2.5f * deltaTime;
    if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS)
        cameraPos += cameraSpeed * cameraFront;
    if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS)
        cameraPos -= cameraSpeed * cameraFront;
    if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS)
        cameraPos -= glm::normalize(glm::cross(cameraFront, cameraUp)) * cameraSpeed;
    if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS)
        cameraPos += glm::normalize(glm::cross(cameraFront, cameraUp)) * cameraSpeed;

    // Reset cube position
    if (glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS) {
        physicsWorld.resetCube();
    }
}

unsigned int compileShader(unsigned int type, const char* source) {
    unsigned int shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    int success;
    char infoLog[512];
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (!success) {
        glGetShaderInfoLog(shader, 512, nullptr, infoLog);
        std::cout << "ERROR::SHADER::COMPILATION_FAILED\n" << infoLog << std::endl;
    }

    return shader;
}

unsigned int createShaderProgram() {
    unsigned int vertexShader = compileShader(GL_VERTEX_SHADER, vertexShaderSource);
    unsigned int fragmentShader = compileShader(GL_FRAGMENT_SHADER, fragmentShaderSource);

    unsigned int shaderProgram = glCreateProgram();
    glAttachShader(shaderProgram, vertexShader);
    glAttachShader(shaderProgram, fragmentShader);
    glLinkProgram(shaderProgram);

    int success;
    char infoLog[512];
    glGetProgramiv(shaderProgram, GL_LINK_STATUS, &success);
    if (!success) {
        glGetProgramInfoLog(shaderProgram, 512, nullptr, infoLog);
        std::cout << "ERROR::SHADER::PROGRAM::LINKING_FAILED\n" << infoLog << std::endl;
    }

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    return shaderProgram;
}

int main() {
    std::cout << "Starting application..." << std::endl;

    // Initialize GLFW
    if (!glfwInit()) {
        std::cout << "Failed to initialize GLFW" << std::endl;
        return -1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif

    // Create window
    GLFWwindow* window = glfwCreateWindow(SCR_WIDTH, SCR_HEIGHT, "Falling Cube with Physics", nullptr, nullptr);
    if (!window) {
        std::cout << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return -1;
    }

    glfwMakeContextCurrent(window);
    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);

    // Initialize GLAD
    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
        std::cout << "Failed to initialize GLAD" << std::endl;
        glfwTerminate();
        return -1;
    }

    // Configure global OpenGL state
    glEnable(GL_DEPTH_TEST);

    // Create shader program
    unsigned int shaderProgram = createShaderProgram();

    // Set up vertex data and buffers
    unsigned int VBO, VAO;
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);

    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);

    // Position attribute
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);

    // Color attribute
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);

    std::cout << "OpenGL setup completed successfully!" << std::endl;

    // Initialize physics
    if (!physicsWorld.init()) {
        std::cout << "Failed to initialize physics. Exiting." << std::endl;
        glfwTerminate();
        return -1;
    }

    // Render loop
    while (!glfwWindowShouldClose(window)) {
        // Calculate delta time
        float currentFrame = glfwGetTime();
        deltaTime = currentFrame - lastFrame;
        lastFrame = currentFrame;

        // Ensure deltaTime is reasonable
        if (deltaTime <= 0.0f) deltaTime = 0.016f;
        if (deltaTime > 0.1f) deltaTime = 0.1f;

        // Process input
        processInput(window);

        // Step the physics simulation
        physicsWorld.stepSimulation(deltaTime);

        // Render
        glClearColor(0.2f, 0.3f, 0.3f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        // Use shader program
        glUseProgram(shaderProgram);

        // Create transformations
        glm::mat4 view = glm::lookAt(cameraPos, cameraPos + cameraFront, cameraUp);
        glm::mat4 projection = glm::perspective(glm::radians(45.0f), (float)SCR_WIDTH / (float)SCR_HEIGHT, 0.1f, 100.0f);

        // Get cube transform from physics
        glm::mat4 cubeModel = physicsWorld.getCubeTransform();

        // Pass matrices to shader
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "view"), 1, GL_FALSE, glm::value_ptr(view));
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "projection"), 1, GL_FALSE, glm::value_ptr(projection));
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(cubeModel));

        // Render cube
        glBindVertexArray(VAO);
        glDrawArrays(GL_TRIANGLES, 0, 36);

        // Render ground (simple plane)
        glm::mat4 groundModel = glm::mat4(1.0f);
        groundModel = glm::translate(groundModel, glm::vec3(0.0f, -0.5f, 0.0f));
        groundModel = glm::scale(groundModel, glm::vec3(10.0f, 0.1f, 10.0f));
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(groundModel));
        glDrawArrays(GL_TRIANGLES, 0, 36);

        // Swap buffers and poll events
        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    // Cleanup
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteProgram(shaderProgram);

    glfwTerminate();

    std::cout << "Application terminated successfully!" << std::endl;
    return 0;
}