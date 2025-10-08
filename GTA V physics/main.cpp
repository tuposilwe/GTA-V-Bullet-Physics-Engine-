#include <iostream>
#include <vector>
#include <cmath>
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <btBulletDynamicsCommon.h>
#define STB_IMAGE_IMPLEMENTATION
#include "stb/stb_image.h"

// Window dimensions
unsigned int SCR_WIDTH = 800;
unsigned int SCR_HEIGHT = 600;

// Camera
glm::vec3 cameraPos = glm::vec3(0.0f, 5.0f, 15.0f);
glm::vec3 cameraFront = glm::vec3(0.0f, 0.0f, -1.0f);
glm::vec3 cameraUp = glm::vec3(0.0f, 1.0f, 0.0f);
glm::vec3 cameraRight = glm::vec3(1.0f, 0.0f, 0.0f);

// Mouse look
bool firstMouse = true;
float yaw = -90.0f;
float pitch = 0.0f;
float lastX = SCR_WIDTH / 2.0f;
float lastY = SCR_HEIGHT / 2.0f;
float fov = 45.0f;

// Mouse picking
bool mousePressed = false;
bool mouseRightPressed = false;

// Timing
float deltaTime = 0.0f;
float lastFrame = 0.0f;

// Physics world management
struct PhysicsWorld {
    btDefaultCollisionConfiguration* collisionConfig;
    btCollisionDispatcher* dispatcher;
    btBroadphaseInterface* broadphase;
    btSequentialImpulseConstraintSolver* solver;
    btDiscreteDynamicsWorld* dynamicsWorld;

    std::vector<btRigidBody*> rigidBodies;
    btRigidBody* groundBody;
    btRigidBody* pickedBody = nullptr;
    btTypedConstraint* pickConstraint = nullptr;
    float pickDistance = 0.0f;

    bool initialized;

    PhysicsWorld() : collisionConfig(nullptr), dispatcher(nullptr), broadphase(nullptr),
        solver(nullptr), dynamicsWorld(nullptr), groundBody(nullptr),
        initialized(false) {
    }

    bool init() {
        std::cout << "Initializing Bullet Physics..." << std::endl;

        try {
            collisionConfig = new btDefaultCollisionConfiguration();
            dispatcher = new btCollisionDispatcher(collisionConfig);
            broadphase = new btDbvtBroadphase();
            solver = new btSequentialImpulseConstraintSolver();
            dynamicsWorld = new btDiscreteDynamicsWorld(dispatcher, broadphase, solver, collisionConfig);

            dynamicsWorld->setGravity(btVector3(0, -9.81, 0));

            createGround();
            createObjects();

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

    void createObjects() {
        // Create 4 cubes
        for (int i = 0; i < 4; ++i) {
            btCollisionShape* cubeShape = new btBoxShape(btVector3(0.5, 0.5, 0.5));
            btDefaultMotionState* cubeMotionState = new btDefaultMotionState(
                btTransform(btQuaternion(0, 0, 0, 1), btVector3(i * 2.0f - 3.0f, 8 + i * 1.0f, 0)));

            btScalar mass = 1.0f;
            btVector3 cubeInertia(0, 0, 0);
            cubeShape->calculateLocalInertia(mass, cubeInertia);

            btRigidBody::btRigidBodyConstructionInfo cubeCI(mass, cubeMotionState, cubeShape, cubeInertia);
            btRigidBody* cubeBody = new btRigidBody(cubeCI);
            cubeBody->setRestitution(0.3f);
            cubeBody->setFriction(0.5f);

            dynamicsWorld->addRigidBody(cubeBody);
            rigidBodies.push_back(cubeBody);
        }

        // Create sphere
        btCollisionShape* sphereShape = new btSphereShape(1.0f);
        btDefaultMotionState* sphereMotionState = new btDefaultMotionState(
            btTransform(btQuaternion(0, 0, 0, 1), btVector3(-2.0f, 12.0f, 2.0f)));

        btScalar sphereMass = 2.0f;
        btVector3 sphereInertia(0, 0, 0);
        sphereShape->calculateLocalInertia(sphereMass, sphereInertia);

        btRigidBody::btRigidBodyConstructionInfo sphereCI(sphereMass, sphereMotionState, sphereShape, sphereInertia);
        btRigidBody* sphereBody = new btRigidBody(sphereCI);
        sphereBody->setRestitution(0.7f);
        sphereBody->setFriction(0.3f);

        dynamicsWorld->addRigidBody(sphereBody);
        rigidBodies.push_back(sphereBody);

        // Create cylinder
        btCollisionShape* cylinderShape = new btCylinderShape(btVector3(0.5f, 1.0f, 0.5f));
        btDefaultMotionState* cylinderMotionState = new btDefaultMotionState(
            btTransform(btQuaternion(0, 0, 0, 1), btVector3(2.0f, 12.0f, -2.0f)));

        btScalar cylinderMass = 3.0f;
        btVector3 cylinderInertia(0, 0, 0);
        cylinderShape->calculateLocalInertia(cylinderMass, cylinderInertia);

        btRigidBody::btRigidBodyConstructionInfo cylinderCI(cylinderMass, cylinderMotionState, cylinderShape, cylinderInertia);
        btRigidBody* cylinderBody = new btRigidBody(cylinderCI);
        cylinderBody->setRestitution(0.4f);
        cylinderBody->setFriction(0.6f);

        dynamicsWorld->addRigidBody(cylinderBody);
        rigidBodies.push_back(cylinderBody);
    }

    glm::vec3 screenToWorld(const glm::vec2& screenPos, const glm::mat4& view, const glm::mat4& projection) {
        float x = (2.0f * screenPos.x) / SCR_WIDTH - 1.0f;
        float y = 1.0f - (2.0f * screenPos.y) / SCR_HEIGHT;

        glm::vec4 rayClip = glm::vec4(x, y, -1.0f, 1.0f);
        glm::vec4 rayEye = glm::inverse(projection) * rayClip;
        rayEye = glm::vec4(rayEye.x, rayEye.y, -1.0f, 0.0f);

        glm::vec3 rayWorld = glm::vec3(glm::inverse(view) * rayEye);
        rayWorld = glm::normalize(rayWorld);

        return rayWorld;
    }

    void pickObject(const glm::vec2& mousePos, const glm::mat4& view, const glm::mat4& projection) {
        if (pickedBody) {
            return;
        }

        glm::vec3 rayWorld = screenToWorld(mousePos, view, projection);
        glm::vec3 rayFrom = cameraPos;
        glm::vec3 rayTo = cameraPos + rayWorld * 100.0f;

        btVector3 btRayFrom(rayFrom.x, rayFrom.y, rayFrom.z);
        btVector3 btRayTo(rayTo.x, rayTo.y, rayTo.z);

        btCollisionWorld::ClosestRayResultCallback rayCallback(btRayFrom, btRayTo);

        if (dynamicsWorld) {
            dynamicsWorld->rayTest(btRayFrom, btRayTo, rayCallback);

            if (rayCallback.hasHit() && rayCallback.m_collisionObject) {
                const btCollisionObject* obj = rayCallback.m_collisionObject;
                btRigidBody* body = const_cast<btRigidBody*>(btRigidBody::upcast(obj));

                if (body && body != groundBody) {
                    pickedBody = body;
                    pickedBody->setActivationState(DISABLE_DEACTIVATION);

                    pickDistance = (rayCallback.m_hitPointWorld - btRayFrom).length();
                    btVector3 localPivot = body->getCenterOfMassTransform().inverse() * rayCallback.m_hitPointWorld;

                    pickConstraint = new btPoint2PointConstraint(*body, localPivot);
                    dynamicsWorld->addConstraint(pickConstraint, true);

                    std::cout << "Picked object! Distance: " << pickDistance << std::endl;
                }
            }
        }
    }

    void movePickedObject(const glm::vec2& mousePos, const glm::mat4& view, const glm::mat4& projection) {
        if (!pickedBody || !pickConstraint) return;

        glm::vec3 rayWorld = screenToWorld(mousePos, view, projection);
        glm::vec3 rayFrom = cameraPos;
        glm::vec3 newPivotWorld = cameraPos + rayWorld * pickDistance;

        btVector3 btNewPivot(newPivotWorld.x, newPivotWorld.y, newPivotWorld.z);

        btPoint2PointConstraint* p2p = static_cast<btPoint2PointConstraint*>(pickConstraint);
        if (p2p) {
            p2p->setPivotB(btNewPivot);
        }
    }

    void releasePickedObject() {
        if (pickConstraint && dynamicsWorld) {
            dynamicsWorld->removeConstraint(pickConstraint);
            delete pickConstraint;
            pickConstraint = nullptr;
        }

        if (pickedBody) {
            pickedBody->forceActivationState(ACTIVE_TAG);
            pickedBody->setDeactivationTime(0.0f);
            pickedBody = nullptr;
        }

        pickDistance = 0.0f;
        std::cout << "Released object!" << std::endl;
    }

    void stepSimulation(float dt) {
        if (initialized && dynamicsWorld) {
            dynamicsWorld->stepSimulation(dt, 10);
        }
    }

    glm::mat4 getTransform(int index) {
        if (!initialized || index < 0 || index >= rigidBodies.size() || !rigidBodies[index]) {
            return glm::mat4(1.0f);
        }

        btTransform transform;
        if (rigidBodies[index]->getMotionState()) {
            rigidBodies[index]->getMotionState()->getWorldTransform(transform);
        }
        else {
            transform = rigidBodies[index]->getWorldTransform();
        }

        float matrix[16];
        transform.getOpenGLMatrix(matrix);
        return glm::make_mat4(matrix);
    }

    int getObjectCount() {
        return rigidBodies.size();
    }

    void cleanup() {
        std::cout << "Cleaning up physics..." << std::endl;

        releasePickedObject();

        if (dynamicsWorld) {
            for (btRigidBody* body : rigidBodies) {
                if (body) {
                    dynamicsWorld->removeRigidBody(body);
                    delete body;
                }
            }
            rigidBodies.clear();

            if (groundBody) {
                dynamicsWorld->removeRigidBody(groundBody);
                delete groundBody;
                groundBody = nullptr;
            }
        }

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

// Vertex shader source with texture coordinates
const char* vertexShaderSource = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec2 aTexCoord;

out vec3 FragPos;
out vec3 Normal;
out vec2 TexCoord;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

void main()
{
    FragPos = vec3(model * vec4(aPos, 1.0));
    Normal = mat3(transpose(inverse(model))) * aNormal;
    TexCoord = aTexCoord;
    
    gl_Position = projection * view * vec4(FragPos, 1.0);
}
)";

// Fragment shader source with texture
const char* fragmentShaderSource = R"(
#version 330 core
out vec4 FragColor;

in vec3 FragPos;
in vec3 Normal;
in vec2 TexCoord;

uniform sampler2D texture1;
uniform vec3 lightPos;
uniform vec3 viewPos;
uniform vec3 lightColor;
uniform bool useTexture;
uniform bool isGround;

void main()
{
    // Ambient
    float ambientStrength = 0.3;
    vec3 ambient = ambientStrength * lightColor;
    
    // Diffuse 
    vec3 norm = normalize(Normal);
    vec3 lightDir = normalize(lightPos - FragPos);
    float diff = max(dot(norm, lightDir), 0.0);
    vec3 diffuse = diff * lightColor;
    
    // Specular
    float specularStrength = 0.5;
    vec3 viewDir = normalize(viewPos - FragPos);
    vec3 reflectDir = reflect(-lightDir, norm);
    float spec = pow(max(dot(viewDir, reflectDir), 0.0), 32);
    vec3 specular = specularStrength * spec * lightColor;
    
    vec3 result;
    if(useTexture) {
        vec4 texColor = texture(texture1, TexCoord);
        
        // For ground, apply tiling and darken a bit
        if(isGround) {
            // Tile the texture more for ground
            vec2 tiledTexCoord = TexCoord * 10.0; // 10x tiling
            texColor = texture(texture1, tiledTexCoord);
            // Darken the ground texture
            texColor.rgb *= 0.8;
        }
        
        result = (ambient + diffuse + specular) * texColor.rgb;
    } else {
        // Default colors for different object types
        vec3 objectColor;
        if(isGround) {
            objectColor = vec3(0.3, 0.3, 0.3); // Ground color
        } else {
            objectColor = vec3(0.8, 0.8, 0.8); // Default object color
        }
        result = (ambient + diffuse + specular) * objectColor;
    }
    
    FragColor = vec4(result, 1.0);
}
)";

// Function to generate sphere vertices with normals and texture coordinates
void generateSphere(float radius, int sectors, int stacks,
    std::vector<float>& vertices, std::vector<unsigned int>& indices) {
    const float PI = 3.14159265359f;

    float x, y, z, xy;
    float nx, ny, nz, lengthInv = 1.0f / radius;
    float s, t;

    float sectorStep = 2 * PI / sectors;
    float stackStep = PI / stacks;
    float sectorAngle, stackAngle;

    // Generate vertices
    for (int i = 0; i <= stacks; ++i) {
        stackAngle = PI / 2 - i * stackStep;
        xy = radius * cosf(stackAngle);
        z = radius * sinf(stackAngle);

        for (int j = 0; j <= sectors; ++j) {
            sectorAngle = j * sectorStep;

            x = xy * cosf(sectorAngle);
            y = xy * sinf(sectorAngle);

            // Position
            vertices.push_back(x);
            vertices.push_back(y);
            vertices.push_back(z);

            // Normal
            nx = x * lengthInv;
            ny = y * lengthInv;
            nz = z * lengthInv;
            vertices.push_back(nx);
            vertices.push_back(ny);
            vertices.push_back(nz);

            // Texture coordinates
            s = (float)j / sectors;
            t = (float)i / stacks;
            vertices.push_back(s);
            vertices.push_back(t);
        }
    }

    // Generate indices
    unsigned int k1, k2;
    for (int i = 0; i < stacks; ++i) {
        k1 = i * (sectors + 1);
        k2 = k1 + sectors + 1;

        for (int j = 0; j < sectors; ++j, ++k1, ++k2) {
            if (i != 0) {
                indices.push_back(k1);
                indices.push_back(k2);
                indices.push_back(k1 + 1);
            }

            if (i != (stacks - 1)) {
                indices.push_back(k1 + 1);
                indices.push_back(k2);
                indices.push_back(k2 + 1);
            }
        }
    }
}

// Cube vertices with normals and texture coordinates (24 vertices - 4 per face)
float cubeVertices[] = {
    // positions          // normals           // texture coords
    // Back face
    -0.5f, -0.5f, -0.5f,  0.0f, 0.0f, -1.0f,  0.0f, 0.0f,
     0.5f, -0.5f, -0.5f,  0.0f, 0.0f, -1.0f,  1.0f, 0.0f,
     0.5f,  0.5f, -0.5f,  0.0f, 0.0f, -1.0f,  1.0f, 1.0f,
    -0.5f,  0.5f, -0.5f,  0.0f, 0.0f, -1.0f,  0.0f, 1.0f,

    // Front face
    -0.5f, -0.5f,  0.5f,  0.0f, 0.0f, 1.0f,   0.0f, 0.0f,
     0.5f, -0.5f,  0.5f,  0.0f, 0.0f, 1.0f,   1.0f, 0.0f,
     0.5f,  0.5f,  0.5f,  0.0f, 0.0f, 1.0f,   1.0f, 1.0f,
    -0.5f,  0.5f,  0.5f,  0.0f, 0.0f, 1.0f,   0.0f, 1.0f,

    // Left face
    -0.5f, -0.5f, -0.5f,  -1.0f, 0.0f, 0.0f,  1.0f, 0.0f,
    -0.5f, -0.5f,  0.5f,  -1.0f, 0.0f, 0.0f,  0.0f, 0.0f,
    -0.5f,  0.5f,  0.5f,  -1.0f, 0.0f, 0.0f,  0.0f, 1.0f,
    -0.5f,  0.5f, -0.5f,  -1.0f, 0.0f, 0.0f,  1.0f, 1.0f,

    // Right face
     0.5f, -0.5f, -0.5f,  1.0f, 0.0f, 0.0f,   0.0f, 0.0f,
     0.5f, -0.5f,  0.5f,  1.0f, 0.0f, 0.0f,   1.0f, 0.0f,
     0.5f,  0.5f,  0.5f,  1.0f, 0.0f, 0.0f,   1.0f, 1.0f,
     0.5f,  0.5f, -0.5f,  1.0f, 0.0f, 0.0f,   0.0f, 1.0f,

     // Bottom face
     -0.5f, -0.5f, -0.5f,  0.0f, -1.0f, 0.0f,  0.0f, 1.0f,
      0.5f, -0.5f, -0.5f,  0.0f, -1.0f, 0.0f,  1.0f, 1.0f,
      0.5f, -0.5f,  0.5f,  0.0f, -1.0f, 0.0f,  1.0f, 0.0f,
     -0.5f, -0.5f,  0.5f,  0.0f, -1.0f, 0.0f,  0.0f, 0.0f,

     // Top face
     -0.5f,  0.5f, -0.5f,  0.0f, 1.0f, 0.0f,   0.0f, 1.0f,
      0.5f,  0.5f, -0.5f,  0.0f, 1.0f, 0.0f,   1.0f, 1.0f,
      0.5f,  0.5f,  0.5f,  0.0f, 1.0f, 0.0f,   1.0f, 0.0f,
     -0.5f,  0.5f,  0.5f,  0.0f, 1.0f, 0.0f,   0.0f, 0.0f
};

// Cube indices (2 triangles per face)
unsigned int cubeIndices[] = {
    // Back face
    0, 1, 2,
    2, 3, 0,
    // Front face
    4, 5, 6,
    6, 7, 4,
    // Left face
    8, 9, 10,
    10, 11, 8,
    // Right face
    12, 13, 14,
    14, 15, 12,
    // Bottom face
    16, 17, 18,
    18, 19, 16,
    // Top face
    20, 21, 22,
    22, 23, 20
};

// Cylinder vertices with normals and texture coordinates
float cylinderVertices[] = {
    // positions          // normals           // texture coords
    // Back face
    -0.5f, -1.0f, -0.5f,  0.0f, 0.0f, -1.0f,  0.0f, 0.0f,
     0.5f, -1.0f, -0.5f,  0.0f, 0.0f, -1.0f,  1.0f, 0.0f,
     0.5f,  1.0f, -0.5f,  0.0f, 0.0f, -1.0f,  1.0f, 1.0f,
    -0.5f,  1.0f, -0.5f,  0.0f, 0.0f, -1.0f,  0.0f, 1.0f,

    // Front face
    -0.5f, -1.0f,  0.5f,  0.0f, 0.0f, 1.0f,   0.0f, 0.0f,
     0.5f, -1.0f,  0.5f,  0.0f, 0.0f, 1.0f,   1.0f, 0.0f,
     0.5f,  1.0f,  0.5f,  0.0f, 0.0f, 1.0f,   1.0f, 1.0f,
    -0.5f,  1.0f,  0.5f,  0.0f, 0.0f, 1.0f,   0.0f, 1.0f,

    // Left face
    -0.5f, -1.0f, -0.5f,  -1.0f, 0.0f, 0.0f,  1.0f, 0.0f,
    -0.5f, -1.0f,  0.5f,  -1.0f, 0.0f, 0.0f,  0.0f, 0.0f,
    -0.5f,  1.0f,  0.5f,  -1.0f, 0.0f, 0.0f,  0.0f, 1.0f,
    -0.5f,  1.0f, -0.5f,  -1.0f, 0.0f, 0.0f,  1.0f, 1.0f,

    // Right face
     0.5f, -1.0f, -0.5f,  1.0f, 0.0f, 0.0f,   0.0f, 0.0f,
     0.5f, -1.0f,  0.5f,  1.0f, 0.0f, 0.0f,   1.0f, 0.0f,
     0.5f,  1.0f,  0.5f,  1.0f, 0.0f, 0.0f,   1.0f, 1.0f,
     0.5f,  1.0f, -0.5f,  1.0f, 0.0f, 0.0f,   0.0f, 1.0f,

     // Bottom face
     -0.5f, -1.0f, -0.5f,  0.0f, -1.0f, 0.0f,  0.0f, 1.0f,
      0.5f, -1.0f, -0.5f,  0.0f, -1.0f, 0.0f,  1.0f, 1.0f,
      0.5f, -1.0f,  0.5f,  0.0f, -1.0f, 0.0f,  1.0f, 0.0f,
     -0.5f, -1.0f,  0.5f,  0.0f, -1.0f, 0.0f,  0.0f, 0.0f,

     // Top face
     -0.5f,  1.0f, -0.5f,  0.0f, 1.0f, 0.0f,   0.0f, 1.0f,
      0.5f,  1.0f, -0.5f,  0.0f, 1.0f, 0.0f,   1.0f, 1.0f,
      0.5f,  1.0f,  0.5f,  0.0f, 1.0f, 0.0f,   1.0f, 0.0f,
     -0.5f,  1.0f,  0.5f,  0.0f, 1.0f, 0.0f,   0.0f, 0.0f
};

// Cylinder indices (same as cube)
unsigned int cylinderIndices[] = {
    // Back face
    0, 1, 2,
    2, 3, 0,
    // Front face
    4, 5, 6,
    6, 7, 4,
    // Left face
    8, 9, 10,
    10, 11, 8,
    // Right face
    12, 13, 14,
    14, 15, 12,
    // Bottom face
    16, 17, 18,
    18, 19, 16,
    // Top face
    20, 21, 22,
    22, 23, 20
};

// Sphere data
std::vector<float> sphereVertices;
std::vector<unsigned int> sphereIndices;

// Texture loading function
unsigned int loadTexture(const char* path) {
    unsigned int textureID;
    glGenTextures(1, &textureID);

    int width, height, nrComponents;
    unsigned char* data = stbi_load(path, &width, &height, &nrComponents, 0);
    if (data) {
        GLenum format;
        if (nrComponents == 1)
            format = GL_RED;
        else if (nrComponents == 3)
            format = GL_RGB;
        else if (nrComponents == 4)
            format = GL_RGBA;

        glBindTexture(GL_TEXTURE_2D, textureID);
        glTexImage2D(GL_TEXTURE_2D, 0, format, width, height, 0, format, GL_UNSIGNED_BYTE, data);
        glGenerateMipmap(GL_TEXTURE_2D);

        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

        stbi_image_free(data);
        std::cout << "Texture loaded successfully: " << path << std::endl;
    }
    else {
        std::cout << "Texture failed to load at path: " << path << std::endl;
        stbi_image_free(data);
    }

    return textureID;
}

// Function to create a checkerboard texture programmatically
unsigned int createCheckerboardTexture(int checkSize = 8) {
    const int width = 64;
    const int height = 64;
    std::vector<unsigned char> data(width * height * 3);

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            bool isWhite = ((x / checkSize) + (y / checkSize)) % 2 == 0;
            int index = (y * width + x) * 3;
            if (isWhite) {
                data[index] = 255;     // R
                data[index + 1] = 255; // G
                data[index + 2] = 255; // B
            }
            else {
                data[index] = 100;     // R
                data[index + 1] = 100; // G
                data[index + 2] = 100; // B
            }
        }
    }

    unsigned int textureID;
    glGenTextures(1, &textureID);
    glBindTexture(GL_TEXTURE_2D, textureID);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, data.data());
    glGenerateMipmap(GL_TEXTURE_2D);

    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    return textureID;
}

// Function to create a stone/ground-like texture
unsigned int createGroundTexture() {
    const int width = 64;
    const int height = 64;
    std::vector<unsigned char> data(width * height * 3);

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            // Create a stone-like pattern with noise
            float noise1 = (sin(x * 0.3f) * cos(y * 0.3f) + 1.0f) * 0.5f;
            float noise2 = (sin(x * 0.1f) * cos(y * 0.1f) + 1.0f) * 0.5f;

            int baseColor = 120 + int(noise1 * 35);
            int variation = int(noise2 * 20);

            int index = (y * width + x) * 3;
            data[index] = baseColor - variation;        // R
            data[index + 1] = baseColor - variation;    // G
            data[index + 2] = baseColor;                // B (slightly bluer for stone)
        }
    }

    unsigned int textureID;
    glGenTextures(1, &textureID);
    glBindTexture(GL_TEXTURE_2D, textureID);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, data.data());
    glGenerateMipmap(GL_TEXTURE_2D);

    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    return textureID;
}

// Function to create a grid texture for the ground
unsigned int createGridTexture() {
    const int width = 64;
    const int height = 64;
    std::vector<unsigned char> data(width * height * 3);

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            bool isGridLine = (x % 8 == 0) || (y % 8 == 0);
            int index = (y * width + x) * 3;

            if (isGridLine) {
                // Grid lines - dark gray
                data[index] = 80;
                data[index + 1] = 80;
                data[index + 2] = 80;
            }
            else {
                // Base color - light gray
                data[index] = 200;
                data[index + 1] = 200;
                data[index + 2] = 200;
            }
        }
    }

    unsigned int textureID;
    glGenTextures(1, &textureID);
    glBindTexture(GL_TEXTURE_2D, textureID);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, data.data());
    glGenerateMipmap(GL_TEXTURE_2D);

    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    return textureID;
}

void updateCameraVectors() {
    glm::vec3 front;
    front.x = cos(glm::radians(yaw)) * cos(glm::radians(pitch));
    front.y = sin(glm::radians(pitch));
    front.z = sin(glm::radians(yaw)) * cos(glm::radians(pitch));
    cameraFront = glm::normalize(front);

    cameraRight = glm::normalize(glm::cross(cameraFront, glm::vec3(0.0f, 1.0f, 0.0f)));
    cameraUp = glm::normalize(glm::cross(cameraRight, cameraFront));
}

void framebuffer_size_callback(GLFWwindow* window, int width, int height) {
    SCR_WIDTH = width;
    SCR_HEIGHT = height;
    glViewport(0, 0, width, height);
    std::cout << "Window resized to: " << width << "x" << height << std::endl;
}

void mouse_callback(GLFWwindow* window, double xpos, double ypos) {
    if (firstMouse) {
        lastX = xpos;
        lastY = ypos;
        firstMouse = false;
        return;
    }

    float xoffset = xpos - lastX;
    float yoffset = lastY - ypos;
    lastX = xpos;
    lastY = ypos;

    float sensitivity = 0.1f;
    xoffset *= sensitivity;
    yoffset *= sensitivity;

    yaw += xoffset;
    pitch += yoffset;

    if (pitch > 89.0f)
        pitch = 89.0f;
    if (pitch < -89.0f)
        pitch = -89.0f;

    updateCameraVectors();
}

void scroll_callback(GLFWwindow* window, double xoffset, double yoffset) {
    fov -= (float)yoffset;
    if (fov < 1.0f)
        fov = 1.0f;
    if (fov > 45.0f)
        fov = 45.0f;
}

void mouse_button_callback(GLFWwindow* window, int button, int action, int mods) {
    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        if (action == GLFW_PRESS) {
            mousePressed = true;

            double xpos, ypos;
            glfwGetCursorPos(window, &xpos, &ypos);

            glm::mat4 view = glm::lookAt(cameraPos, cameraPos + cameraFront, cameraUp);
            glm::mat4 projection = glm::perspective(glm::radians(fov), (float)SCR_WIDTH / (float)SCR_HEIGHT, 0.1f, 100.0f);

            physicsWorld.pickObject(glm::vec2(xpos, ypos), view, projection);
        }
        else if (action == GLFW_RELEASE) {
            mousePressed = false;
            physicsWorld.releasePickedObject();
        }
    }
    else if (button == GLFW_MOUSE_BUTTON_RIGHT) {
        if (action == GLFW_PRESS) {
            mouseRightPressed = true;
            glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
        }
        else if (action == GLFW_RELEASE) {
            mouseRightPressed = false;
            glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
            firstMouse = true;
        }
    }
}

void processInput(GLFWwindow* window) {
    if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
        glfwSetWindowShouldClose(window, true);

    float cameraSpeed = 5.0f * deltaTime;
    if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS)
        cameraPos += cameraSpeed * cameraFront;
    if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS)
        cameraPos -= cameraSpeed * cameraFront;
    if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS)
        cameraPos -= cameraRight * cameraSpeed;
    if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS)
        cameraPos += cameraRight * cameraSpeed;
    if (glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS)
        cameraPos += cameraUp * cameraSpeed;
    if (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS)
        cameraPos -= cameraUp * cameraSpeed;

    if (glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS) {
        cameraPos = glm::vec3(0.0f, 5.0f, 15.0f);
        yaw = -90.0f;
        pitch = 0.0f;
        updateCameraVectors();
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
    std::cout << "Controls:" << std::endl;
    std::cout << "  - WASD: Move camera" << std::endl;
    std::cout << "  - Space/Shift: Move up/down" << std::endl;
    std::cout << "  - Right Click + Drag: Look around" << std::endl;
    std::cout << "  - Left Click: Pick up objects" << std::endl;
    std::cout << "  - Mouse Wheel: Zoom in/out" << std::endl;
    std::cout << "  - R: Reset camera position" << std::endl;
    std::cout << "  - ESC: Quit" << std::endl;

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

    GLFWwindow* window = glfwCreateWindow(SCR_WIDTH, SCR_HEIGHT, "Physics Sandbox - Textured Objects & Ground", nullptr, nullptr);
    if (!window) {
        std::cout << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return -1;
    }

    glfwMakeContextCurrent(window);
    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);
    glfwSetCursorPosCallback(window, mouse_callback);
    glfwSetMouseButtonCallback(window, mouse_button_callback);
    glfwSetScrollCallback(window, scroll_callback);

    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
        std::cout << "Failed to initialize GLAD" << std::endl;
        glfwTerminate();
        return -1;
    }

    glEnable(GL_DEPTH_TEST);

    unsigned int shaderProgram = createShaderProgram();

    // Generate real sphere geometry with texture coordinates
    std::cout << "Generating sphere geometry..." << std::endl;
    generateSphere(1.0f, 36, 18, sphereVertices, sphereIndices);
    std::cout << "Sphere vertices: " << sphereVertices.size() / 8 << std::endl;
    std::cout << "Sphere indices: " << sphereIndices.size() << std::endl;

    // Create textures
    std::cout << "Creating textures..." << std::endl;
    unsigned int cubeTexture = createCheckerboardTexture(4);
    unsigned int sphereTexture = createCheckerboardTexture(8);
    unsigned int cylinderTexture = createCheckerboardTexture(6);
    unsigned int groundTexture = createGridTexture(); // You can also use createGroundTexture() for a stone look

    // Set up vertex data and buffers for different shapes using EBOs
    unsigned int cubeVAO, cubeVBO, cubeEBO;
    glGenVertexArrays(1, &cubeVAO);
    glGenBuffers(1, &cubeVBO);
    glGenBuffers(1, &cubeEBO);

    glBindVertexArray(cubeVAO);
    glBindBuffer(GL_ARRAY_BUFFER, cubeVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(cubeVertices), cubeVertices, GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, cubeEBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(cubeIndices), cubeIndices, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);

    unsigned int sphereVAO, sphereVBO, sphereEBO;
    glGenVertexArrays(1, &sphereVAO);
    glGenBuffers(1, &sphereVBO);
    glGenBuffers(1, &sphereEBO);

    glBindVertexArray(sphereVAO);
    glBindBuffer(GL_ARRAY_BUFFER, sphereVBO);
    glBufferData(GL_ARRAY_BUFFER, sphereVertices.size() * sizeof(float), sphereVertices.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, sphereEBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sphereIndices.size() * sizeof(unsigned int), sphereIndices.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);

    unsigned int cylinderVAO, cylinderVBO, cylinderEBO;
    glGenVertexArrays(1, &cylinderVAO);
    glGenBuffers(1, &cylinderVBO);
    glGenBuffers(1, &cylinderEBO);

    glBindVertexArray(cylinderVAO);
    glBindBuffer(GL_ARRAY_BUFFER, cylinderVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(cylinderVertices), cylinderVertices, GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, cylinderEBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(cylinderIndices), cylinderIndices, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);

    std::cout << "OpenGL setup completed successfully!" << std::endl;
    std::cout << "Using real sphere geometry with " << sphereIndices.size() << " triangles" << std::endl;

    if (!physicsWorld.init()) {
        std::cout << "Failed to initialize physics. Exiting." << std::endl;
        glfwTerminate();
        return -1;
    }

    // Light setup
    glm::vec3 lightPos(5.0f, 10.0f, 5.0f);
    glm::vec3 lightColor(1.0f, 1.0f, 1.0f);

    while (!glfwWindowShouldClose(window)) {
        float currentFrame = glfwGetTime();
        deltaTime = currentFrame - lastFrame;
        lastFrame = currentFrame;

        if (deltaTime <= 0.0f) deltaTime = 0.016f;
        if (deltaTime > 0.1f) deltaTime = 0.1f;

        processInput(window);

        if (mousePressed) {
            double xpos, ypos;
            glfwGetCursorPos(window, &xpos, &ypos);

            glm::mat4 view = glm::lookAt(cameraPos, cameraPos + cameraFront, cameraUp);
            glm::mat4 projection = glm::perspective(glm::radians(fov), (float)SCR_WIDTH / (float)SCR_HEIGHT, 0.1f, 100.0f);

            physicsWorld.movePickedObject(glm::vec2(xpos, ypos), view, projection);
        }

        physicsWorld.stepSimulation(deltaTime);

        glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glUseProgram(shaderProgram);

        glm::mat4 view = glm::lookAt(cameraPos, cameraPos + cameraFront, cameraUp);
        glm::mat4 projection = glm::perspective(glm::radians(fov), (float)SCR_WIDTH / (float)SCR_HEIGHT, 0.1f, 100.0f);

        // Set shader uniforms
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "view"), 1, GL_FALSE, glm::value_ptr(view));
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "projection"), 1, GL_FALSE, glm::value_ptr(projection));
        glUniform3fv(glGetUniformLocation(shaderProgram, "lightPos"), 1, glm::value_ptr(lightPos));
        glUniform3fv(glGetUniformLocation(shaderProgram, "viewPos"), 1, glm::value_ptr(cameraPos));
        glUniform3fv(glGetUniformLocation(shaderProgram, "lightColor"), 1, glm::value_ptr(lightColor));

        // Render objects with textures
        for (int i = 0; i < physicsWorld.getObjectCount(); ++i) {
            glm::mat4 model = physicsWorld.getTransform(i);
            glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(model));
            glUniform1i(glGetUniformLocation(shaderProgram, "isGround"), 0); // Not ground

            if (i < 4) { // First 4 objects are cubes
                glUniform1i(glGetUniformLocation(shaderProgram, "useTexture"), 1);
                glActiveTexture(GL_TEXTURE0);
                glBindTexture(GL_TEXTURE_2D, cubeTexture);
                glUniform1i(glGetUniformLocation(shaderProgram, "texture1"), 0);
                glBindVertexArray(cubeVAO);
                glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, 0);
            }
            else if (i == 4) { // 5th object is sphere
                glUniform1i(glGetUniformLocation(shaderProgram, "useTexture"), 1);
                glActiveTexture(GL_TEXTURE0);
                glBindTexture(GL_TEXTURE_2D, sphereTexture);
                glUniform1i(glGetUniformLocation(shaderProgram, "texture1"), 0);
                glBindVertexArray(sphereVAO);
                glDrawElements(GL_TRIANGLES, sphereIndices.size(), GL_UNSIGNED_INT, 0);
            }
            else { // 6th object is cylinder
                glUniform1i(glGetUniformLocation(shaderProgram, "useTexture"), 1);
                glActiveTexture(GL_TEXTURE0);
                glBindTexture(GL_TEXTURE_2D, cylinderTexture);
                glUniform1i(glGetUniformLocation(shaderProgram, "texture1"), 0);
                glBindVertexArray(cylinderVAO);
                glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, 0);
            }
        }

        // Render ground with texture
        glm::mat4 groundModel = glm::mat4(1.0f);
        groundModel = glm::translate(groundModel, glm::vec3(0.0f, -0.5f, 0.0f));
        groundModel = glm::scale(groundModel, glm::vec3(20.0f, 0.1f, 20.0f));
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(groundModel));
        glUniform1i(glGetUniformLocation(shaderProgram, "useTexture"), 1);
        glUniform1i(glGetUniformLocation(shaderProgram, "isGround"), 1); // This is ground

        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, groundTexture);
        glUniform1i(glGetUniformLocation(shaderProgram, "texture1"), 0);

        glBindVertexArray(cubeVAO);
        glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, 0);

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    // Cleanup
    glDeleteVertexArrays(1, &cubeVAO);
    glDeleteVertexArrays(1, &sphereVAO);
    glDeleteVertexArrays(1, &cylinderVAO);
    glDeleteBuffers(1, &cubeVBO);
    glDeleteBuffers(1, &sphereVBO);
    glDeleteBuffers(1, &cylinderVBO);
    glDeleteBuffers(1, &cubeEBO);
    glDeleteBuffers(1, &sphereEBO);
    glDeleteBuffers(1, &cylinderEBO);
    glDeleteTextures(1, &cubeTexture);
    glDeleteTextures(1, &sphereTexture);
    glDeleteTextures(1, &cylinderTexture);
    glDeleteTextures(1, &groundTexture);
    glDeleteProgram(shaderProgram);

    glfwTerminate();

    std::cout << "Application terminated successfully!" << std::endl;
    return 0;
}