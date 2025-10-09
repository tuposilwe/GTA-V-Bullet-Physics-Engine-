#include <iostream>
#include <vector>
#include <cmath>
#include <map>
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <btBulletDynamicsCommon.h>
#define STB_IMAGE_IMPLEMENTATION
#include "stb/stb_image.h"

// Assimp includes
#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>

// Window dimensions
unsigned int SCR_WIDTH = 800;
unsigned int SCR_HEIGHT = 600;

// Shadow map dimensions
const unsigned int SHADOW_WIDTH = 2048;
const unsigned int SHADOW_HEIGHT = 2048;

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

// Light properties
glm::vec3 lightPos = glm::vec3(0.0f, 8.0f, 0.0f);
glm::vec3 lightColor = glm::vec3(1.0f, 1.0f, 0.9f);
float lightIntensity = 1.0f;
bool lightMoving = false;

// Shadow properties
bool shadowsEnabled = true;
float shadowBias = 0.005f;

// Key states
bool lKeyPressed = false;
bool tKeyPressed = false;
bool mKeyPressed = false;



// Model class to handle Assimp model loading
struct Model {
    struct Mesh {
        unsigned int VAO, VBO, EBO;
        unsigned int indexCount;
        unsigned int materialIndex;
    };

    struct Material {
        glm::vec3 diffuseColor;
        unsigned int diffuseTexture;
        bool hasTexture;
    };

    std::vector<Mesh> meshes;
    std::vector<Material> materials;
    std::string directory;
    bool loaded = false;
    std::string name;

    void loadModel(const std::string& path) {
        Assimp::Importer importer;
        const aiScene* scene = importer.ReadFile(path,
            aiProcess_Triangulate |
            aiProcess_FlipUVs |
            aiProcess_CalcTangentSpace |
            aiProcess_GenNormals);

        if (!scene || scene->mFlags & AI_SCENE_FLAGS_INCOMPLETE || !scene->mRootNode) {
            std::cout << "ERROR::ASSIMP:: " << importer.GetErrorString() << std::endl;
            return;
        }

        directory = path.substr(0, path.find_last_of('/'));
        name = path.substr(path.find_last_of('/') + 1);
        processNode(scene->mRootNode, scene);
        loadMaterials(scene);
        loaded = true;

        std::cout << "Loaded model: " << path << std::endl;
        std::cout << " - Meshes: " << meshes.size() << std::endl;
        std::cout << " - Materials: " << materials.size() << std::endl;
    }

    void render(unsigned int shaderProgram) {
        if (!loaded) return;

        for (auto& mesh : meshes) {
            auto& material = materials[mesh.materialIndex];

            glUniform1i(glGetUniformLocation(shaderProgram, "useTexture"), material.hasTexture);
            glUniform3fv(glGetUniformLocation(shaderProgram, "materialColor"), 1, glm::value_ptr(material.diffuseColor));

            if (material.hasTexture) {
                glActiveTexture(GL_TEXTURE1);
                glBindTexture(GL_TEXTURE_2D, material.diffuseTexture);
                glUniform1i(glGetUniformLocation(shaderProgram, "texture1"), 1);
            }

            glBindVertexArray(mesh.VAO);
            glDrawElements(GL_TRIANGLES, mesh.indexCount, GL_UNSIGNED_INT, 0);
        }
    }

    void renderShadow(unsigned int shadowShader) {
        if (!loaded) return;

        for (auto& mesh : meshes) {
            glBindVertexArray(mesh.VAO);
            glDrawElements(GL_TRIANGLES, mesh.indexCount, GL_UNSIGNED_INT, 0);
        }
    }

private:
    void processNode(aiNode* node, const aiScene* scene) {
        // Process each mesh located at the current node
        for (unsigned int i = 0; i < node->mNumMeshes; i++) {
            aiMesh* mesh = scene->mMeshes[node->mMeshes[i]];
            meshes.push_back(processMesh(mesh, scene));
        }

        // Process each of the children nodes
        for (unsigned int i = 0; i < node->mNumChildren; i++) {
            processNode(node->mChildren[i], scene);
        }
    }

    Mesh processMesh(aiMesh* mesh, const aiScene* scene) {
        std::vector<float> vertices;
        std::vector<unsigned int> indices;

        // Process vertices
        for (unsigned int i = 0; i < mesh->mNumVertices; i++) {
            // Position
            vertices.push_back(mesh->mVertices[i].x);
            vertices.push_back(mesh->mVertices[i].y);
            vertices.push_back(mesh->mVertices[i].z);

            // Normal
            if (mesh->HasNormals()) {
                vertices.push_back(mesh->mNormals[i].x);
                vertices.push_back(mesh->mNormals[i].y);
                vertices.push_back(mesh->mNormals[i].z);
            }
            else {
                vertices.push_back(0.0f);
                vertices.push_back(1.0f);
                vertices.push_back(0.0f);
            }

            // Texture coordinates
            if (mesh->mTextureCoords[0]) {
                vertices.push_back(mesh->mTextureCoords[0][i].x);
                vertices.push_back(mesh->mTextureCoords[0][i].y);
            }
            else {
                vertices.push_back(0.0f);
                vertices.push_back(0.0f);
            }
        }

        // Process indices
        for (unsigned int i = 0; i < mesh->mNumFaces; i++) {
            aiFace face = mesh->mFaces[i];
            for (unsigned int j = 0; j < face.mNumIndices; j++) {
                indices.push_back(face.mIndices[j]);
            }
        }

        // Create mesh
        Mesh result;
        result.materialIndex = mesh->mMaterialIndex;
        result.indexCount = indices.size();

        glGenVertexArrays(1, &result.VAO);
        glGenBuffers(1, &result.VBO);
        glGenBuffers(1, &result.EBO);

        glBindVertexArray(result.VAO);

        glBindBuffer(GL_ARRAY_BUFFER, result.VBO);
        glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(), GL_STATIC_DRAW);

        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, result.EBO);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.size() * sizeof(unsigned int), indices.data(), GL_STATIC_DRAW);

        // Vertex positions
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)0);
        // Vertex normals
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
        // Vertex texture coords
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));

        glBindVertexArray(0);

        return result;
    }

    void loadMaterials(const aiScene* scene) {
        materials.resize(scene->mNumMaterials);

        for (unsigned int i = 0; i < scene->mNumMaterials; i++) {
            aiMaterial* material = scene->mMaterials[i];
            Material& mat = materials[i];

            // Default material values
            mat.diffuseColor = glm::vec3(0.8f, 0.8f, 0.8f);
            mat.hasTexture = false;

            // Get diffuse color
            aiColor3D diffuseColor(0.f, 0.f, 0.f);
            if (material->Get(AI_MATKEY_COLOR_DIFFUSE, diffuseColor) == AI_SUCCESS) {
                mat.diffuseColor = glm::vec3(diffuseColor.r, diffuseColor.g, diffuseColor.b);
            }

            // Load diffuse texture
            if (material->GetTextureCount(aiTextureType_DIFFUSE) > 0) {
                aiString texturePath;
                material->GetTexture(aiTextureType_DIFFUSE, 0, &texturePath);
                std::string fullPath = directory + "/" + texturePath.C_Str();
                mat.diffuseTexture = loadTexture(fullPath.c_str());
                mat.hasTexture = true;
            }
            else {
                // Create a default white texture
                mat.diffuseTexture = createDefaultTexture();
                mat.hasTexture = true;
            }
        }
    }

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
            std::cout << "Texture loaded: " << path << std::endl;
        }
        else {
            std::cout << "Texture failed to load: " << path << std::endl;
            stbi_image_free(data);
            textureID = createDefaultTexture();
        }

        return textureID;
    }

    unsigned int createDefaultTexture() {
        unsigned int textureID;
        glGenTextures(1, &textureID);

        const int width = 2;
        const int height = 2;
        unsigned char data[] = {
            255, 255, 255, 255,
            255, 255, 255, 255,
            255, 255, 255, 255,
            255, 255, 255, 255
        };

        glBindTexture(GL_TEXTURE_2D, textureID);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
        glGenerateMipmap(GL_TEXTURE_2D);

        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

        return textureID;
    }
};

// Model management
struct LoadedModel {
    Model model;
    int physicsIndex = -1;  // Index in physics world
    bool active = false;
};

std::vector<LoadedModel> loadedModels;
int currentModelIndex = -1;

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

    int addModel(const glm::vec3& position, float mass = 1.0f) {
        // Create a box collision shape for the model
        btCollisionShape* modelShape = new btBoxShape(btVector3(1.0f, 1.0f, 1.0f));
        btDefaultMotionState* modelMotionState = new btDefaultMotionState(
            btTransform(btQuaternion(0, 0, 0, 1),
                btVector3(position.x, position.y, position.z)));

        btScalar modelMass = mass;
        btVector3 modelInertia(0, 0, 0);
        if (mass > 0.0f) {
            modelShape->calculateLocalInertia(modelMass, modelInertia);
        }

        btRigidBody::btRigidBodyConstructionInfo modelCI(modelMass, modelMotionState, modelShape, modelInertia);
        btRigidBody* modelBody = new btRigidBody(modelCI);
        modelBody->setRestitution(0.4f);
        modelBody->setFriction(0.5f);

        dynamicsWorld->addRigidBody(modelBody);
        rigidBodies.push_back(modelBody);

        return rigidBodies.size() - 1; // Return the index of the new body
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

// [Keep all the shader code, texture functions, and other utilities from previous version]

// Shadow mapping vertex shader
const char* shadowVertexShaderSource = R"(
#version 330 core
layout (location = 0) in vec3 aPos;

uniform mat4 model;
uniform mat4 lightSpaceMatrix;

void main()
{
    gl_Position = lightSpaceMatrix * model * vec4(aPos, 1.0);
}
)";

// Shadow mapping fragment shader
const char* shadowFragmentShaderSource = R"(
#version 330 core

void main()
{
    // gl_FragDepth = gl_FragCoord.z;
}
)";

// Main vertex shader with texture coordinates
const char* vertexShaderSource = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec2 aTexCoord;

out vec3 FragPos;
out vec3 Normal;
out vec2 TexCoord;
out vec4 FragPosLightSpace;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;
uniform mat4 lightSpaceMatrix;

void main()
{
    FragPos = vec3(model * vec4(aPos, 1.0));
    Normal = mat3(transpose(inverse(model))) * aNormal;
    TexCoord = aTexCoord;
    FragPosLightSpace = lightSpaceMatrix * vec4(FragPos, 1.0);
    
    gl_Position = projection * view * vec4(FragPos, 1.0);
}
)";

// Main fragment shader with shadow mapping
const char* fragmentShaderSource = R"(
#version 330 core
out vec4 FragColor;

in vec3 FragPos;
in vec3 Normal;
in vec2 TexCoord;
in vec4 FragPosLightSpace;

// Material properties
uniform sampler2D texture1;
uniform bool useTexture;
uniform bool isGround;
uniform vec3 materialColor;

// Shadow properties
uniform sampler2D shadowMap;
uniform bool shadowsEnabled;
uniform float shadowBias;

// Point light properties
struct PointLight {
    vec3 position;
    vec3 color;
    float intensity;
    
    float constant;
    float linear;
    float quadratic;
};

uniform PointLight light;
uniform vec3 viewPos;

float ShadowCalculation(vec4 fragPosLightSpace, vec3 normal, vec3 lightDir)
{
    if (!shadowsEnabled) {
        return 0.0;
    }
    
    // Perform perspective divide
    vec3 projCoords = fragPosLightSpace.xyz / fragPosLightSpace.w;
    
    // Transform to [0,1] range
    projCoords = projCoords * 0.5 + 0.5;
    
    // Get closest depth value from light's perspective
    float closestDepth = texture(shadowMap, projCoords.xy).r;
    
    // Get depth of current fragment from light's perspective
    float currentDepth = projCoords.z;
    
    // PCF for softer shadows
    float shadow = 0.0;
    vec2 texelSize = 1.0 / textureSize(shadowMap, 0);
    for(int x = -1; x <= 1; ++x)
    {
        for(int y = -1; y <= 1; ++y)
        {
            float pcfDepth = texture(shadowMap, projCoords.xy + vec2(x, y) * texelSize).r;
            shadow += currentDepth - shadowBias > pcfDepth ? 1.0 : 0.0;
        }
    }
    shadow /= 9.0;
    
    // Keep shadow at 0.0 when outside the far plane region of the light's frustum
    if(projCoords.z > 1.0)
        shadow = 0.0;
        
    return shadow;
}

void main()
{
    // Material color
    vec3 finalMaterialColor;
    if(useTexture) {
        vec4 texColor = texture(texture1, TexCoord);
        
        // For ground, apply tiling and darken a bit
        if(isGround) {
            vec2 tiledTexCoord = TexCoord * 10.0;
            texColor = texture(texture1, tiledTexCoord);
            texColor.rgb *= 0.8;
        }
        
        finalMaterialColor = texColor.rgb;
    } else {
        finalMaterialColor = materialColor;
    }
    
    // Ambient
    float ambientStrength = 0.1;
    vec3 ambient = ambientStrength * light.color * light.intensity;
    
    // Diffuse 
    vec3 norm = normalize(Normal);
    vec3 lightDir = normalize(light.position - FragPos);
    float diff = max(dot(norm, lightDir), 0.0);
    vec3 diffuse = diff * light.color * light.intensity;
    
    // Specular
    float specularStrength = 0.5;
    vec3 viewDir = normalize(viewPos - FragPos);
    vec3 reflectDir = reflect(-lightDir, norm);
    float spec = pow(max(dot(viewDir, reflectDir), 0.0), 32);
    vec3 specular = specularStrength * spec * light.color * light.intensity;
    
    // Attenuation
    float distance = length(light.position - FragPos);
    float attenuation = 1.0 / (light.constant + light.linear * distance + light.quadratic * (distance * distance));
    
    ambient *= attenuation;
    diffuse *= attenuation;
    specular *= attenuation;
    
    // Calculate shadow
    float shadow = ShadowCalculation(FragPosLightSpace, norm, lightDir);
    
    vec3 lighting = (ambient + (1.0 - shadow) * (diffuse + specular)) * finalMaterialColor;
    FragColor = vec4(lighting, 1.0);
}
)";

// Light bulb vertex shader (simple)
const char* lightBulbVertexShaderSource = R"(
#version 330 core
layout (location = 0) in vec3 aPos;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

void main()
{
    gl_Position = projection * view * model * vec4(aPos, 1.0);
}
)";

// Light bulb fragment shader
const char* lightBulbFragmentShaderSource = R"(
#version 330 core
out vec4 FragColor;

uniform vec3 lightColor;

void main()
{
    FragColor = vec4(lightColor, 1.0);
}
)";

// Function to create a checkerboard texture
unsigned int createCheckerboardTexture(int checkSize = 8) {
    const int width = 64;
    const int height = 64;
    std::vector<unsigned char> data(width * height * 3);

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            bool isWhite = ((x / checkSize) + (y / checkSize)) % 2 == 0;
            int index = (y * width + x) * 3;
            if (isWhite) {
                data[index] = 255;
                data[index + 1] = 255;
                data[index + 2] = 255;
            }
            else {
                data[index] = 100;
                data[index + 1] = 100;
                data[index + 2] = 100;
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
                data[index] = 80;
                data[index + 1] = 80;
                data[index + 2] = 80;
            }
            else {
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

    if (pitch > 89.0f) pitch = 89.0f;
    if (pitch < -89.0f) pitch = -89.0f;

    updateCameraVectors();
}

void scroll_callback(GLFWwindow* window, double xoffset, double yoffset) {
    fov -= (float)yoffset;
    if (fov < 1.0f) fov = 1.0f;
    if (fov > 45.0f) fov = 45.0f;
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

    // Light controls
    float lightSpeed = 3.0f * deltaTime;
    if (glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS)
        lightPos.y += lightSpeed;
    if (glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS)
        lightPos.y -= lightSpeed;
    if (glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS)
        lightPos.x -= lightSpeed;
    if (glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS)
        lightPos.x += lightSpeed;
    if (glfwGetKey(window, GLFW_KEY_PAGE_UP) == GLFW_PRESS)
        lightPos.z -= lightSpeed;
    if (glfwGetKey(window, GLFW_KEY_PAGE_DOWN) == GLFW_PRESS)
        lightPos.z += lightSpeed;

    // Light intensity controls
    if (glfwGetKey(window, GLFW_KEY_KP_ADD) == GLFW_PRESS) {
        lightIntensity += deltaTime;
        if (lightIntensity > 3.0f) lightIntensity = 3.0f;
    }
    if (glfwGetKey(window, GLFW_KEY_KP_SUBTRACT) == GLFW_PRESS) {
        lightIntensity -= deltaTime;
        if (lightIntensity < 0.1f) lightIntensity = 0.1f;
    }

    // Toggle light movement
    if (glfwGetKey(window, GLFW_KEY_L) == GLFW_PRESS && !lKeyPressed) {
        lightMoving = !lightMoving;
        lKeyPressed = true;
        std::cout << "Light movement: " << (lightMoving ? "ON" : "OFF") << std::endl;
    }
    if (glfwGetKey(window, GLFW_KEY_L) == GLFW_RELEASE) {
        lKeyPressed = false;
    }

    // Toggle shadows
    if (glfwGetKey(window, GLFW_KEY_T) == GLFW_PRESS && !tKeyPressed) {
        shadowsEnabled = !shadowsEnabled;
        tKeyPressed = true;
        std::cout << "Shadows: " << (shadowsEnabled ? "ON" : "OFF") << std::endl;
    }
    if (glfwGetKey(window, GLFW_KEY_T) == GLFW_RELEASE) {
        tKeyPressed = false;
    }

    // Load model when M is pressed
    if (glfwGetKey(window, GLFW_KEY_M) == GLFW_PRESS && !mKeyPressed) {
        // Create a new model
        LoadedModel newModel;

        // Change this path to your actual model file
        std::string modelPath = "grindstone/source/model.fbx"; // Change this path!
        newModel.model.loadModel(modelPath);

        if (newModel.model.loaded) {
            // Add physics body for the model
            newModel.physicsIndex = physicsWorld.addModel(glm::vec3(0.0f, 10.0f, 0.0f), 2.0f);
            newModel.active = true;
            loadedModels.push_back(newModel);
            currentModelIndex = loadedModels.size() - 1;

            std::cout << "Successfully loaded model: " << modelPath << std::endl;
            std::cout << "Model physics index: " << newModel.physicsIndex << std::endl;
        }
        else {
            std::cout << "Failed to load model: " << modelPath << std::endl;
            std::cout << "Please make sure the model file exists and the path is correct." << std::endl;
        }
        mKeyPressed = true;
    }
    if (glfwGetKey(window, GLFW_KEY_M) == GLFW_RELEASE) {
        mKeyPressed = false;
    }

    if (glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS) {
        cameraPos = glm::vec3(0.0f, 5.0f, 15.0f);
        yaw = -90.0f;
        pitch = 0.0f;
        updateCameraVectors();
        lightPos = glm::vec3(0.0f, 8.0f, 0.0f);
        lightIntensity = 1.0f;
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

unsigned int createShaderProgram(const char* vertexSource, const char* fragmentSource) {
    unsigned int vertexShader = compileShader(GL_VERTEX_SHADER, vertexSource);
    unsigned int fragmentShader = compileShader(GL_FRAGMENT_SHADER, fragmentSource);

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

// Function to configure depth map FBO
void configureDepthMapFBO(unsigned int& depthMapFBO, unsigned int& depthMap) {
    glGenFramebuffers(1, &depthMapFBO);
    glGenTextures(1, &depthMap);
    glBindTexture(GL_TEXTURE_2D, depthMap);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, SHADOW_WIDTH, SHADOW_HEIGHT, 0, GL_DEPTH_COMPONENT, GL_FLOAT, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    float borderColor[] = { 1.0f, 1.0f, 1.0f, 1.0f };
    glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, borderColor);

    glBindFramebuffer(GL_FRAMEBUFFER, depthMapFBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depthMap, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

// [Keep all the primitive shape vertex data and generation functions]

// Cube vertices with normals and texture coordinates
float cubeVertices[] = {
    // positions          // normals           // texture coords
    -0.5f, -0.5f, -0.5f,  0.0f, 0.0f, -1.0f,  0.0f, 0.0f,
     0.5f, -0.5f, -0.5f,  0.0f, 0.0f, -1.0f,  1.0f, 0.0f,
     0.5f,  0.5f, -0.5f,  0.0f, 0.0f, -1.0f,  1.0f, 1.0f,
    -0.5f,  0.5f, -0.5f,  0.0f, 0.0f, -1.0f,  0.0f, 1.0f,

    -0.5f, -0.5f,  0.5f,  0.0f, 0.0f, 1.0f,   0.0f, 0.0f,
     0.5f, -0.5f,  0.5f,  0.0f, 0.0f, 1.0f,   1.0f, 0.0f,
     0.5f,  0.5f,  0.5f,  0.0f, 0.0f, 1.0f,   1.0f, 1.0f,
    -0.5f,  0.5f,  0.5f,  0.0f, 0.0f, 1.0f,   0.0f, 1.0f,

    -0.5f, -0.5f, -0.5f,  -1.0f, 0.0f, 0.0f,  1.0f, 0.0f,
    -0.5f, -0.5f,  0.5f,  -1.0f, 0.0f, 0.0f,  0.0f, 0.0f,
    -0.5f,  0.5f,  0.5f,  -1.0f, 0.0f, 0.0f,  0.0f, 1.0f,
    -0.5f,  0.5f, -0.5f,  -1.0f, 0.0f, 0.0f,  1.0f, 1.0f,

     0.5f, -0.5f, -0.5f,  1.0f, 0.0f, 0.0f,   0.0f, 0.0f,
     0.5f, -0.5f,  0.5f,  1.0f, 0.0f, 0.0f,   1.0f, 0.0f,
     0.5f,  0.5f,  0.5f,  1.0f, 0.0f, 0.0f,   1.0f, 1.0f,
     0.5f,  0.5f, -0.5f,  1.0f, 0.0f, 0.0f,   0.0f, 1.0f,

     -0.5f, -0.5f, -0.5f,  0.0f, -1.0f, 0.0f,  0.0f, 1.0f,
      0.5f, -0.5f, -0.5f,  0.0f, -1.0f, 0.0f,  1.0f, 1.0f,
      0.5f, -0.5f,  0.5f,  0.0f, -1.0f, 0.0f,  1.0f, 0.0f,
     -0.5f, -0.5f,  0.5f,  0.0f, -1.0f, 0.0f,  0.0f, 0.0f,

     -0.5f,  0.5f, -0.5f,  0.0f, 1.0f, 0.0f,   0.0f, 1.0f,
      0.5f,  0.5f, -0.5f,  0.0f, 1.0f, 0.0f,   1.0f, 1.0f,
      0.5f,  0.5f,  0.5f,  0.0f, 1.0f, 0.0f,   1.0f, 0.0f,
     -0.5f,  0.5f,  0.5f,  0.0f, 1.0f, 0.0f,   0.0f, 0.0f
};

// Cube indices
unsigned int cubeIndices[] = {
    0, 1, 2, 2, 3, 0,
    4, 5, 6, 6, 7, 4,
    8, 9, 10, 10, 11, 8,
    12, 13, 14, 14, 15, 12,
    16, 17, 18, 18, 19, 16,
    20, 21, 22, 22, 23, 20
};

// Function to generate sphere vertices and indices
void generateSphere(float radius, int sectors, int stacks, std::vector<float>& vertices, std::vector<unsigned int>& indices) {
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

// Cylinder vertices
float cylinderVertices[] = {
    // positions          // normals           // texture coords
    -0.5f, -1.0f, -0.5f,  0.0f, 0.0f, -1.0f,  0.0f, 0.0f,
     0.5f, -1.0f, -0.5f,  0.0f, 0.0f, -1.0f,  1.0f, 0.0f,
     0.5f,  1.0f, -0.5f,  0.0f, 0.0f, -1.0f,  1.0f, 1.0f,
    -0.5f,  1.0f, -0.5f,  0.0f, 0.0f, -1.0f,  0.0f, 1.0f,

    -0.5f, -1.0f,  0.5f,  0.0f, 0.0f, 1.0f,   0.0f, 0.0f,
     0.5f, -1.0f,  0.5f,  0.0f, 0.0f, 1.0f,   1.0f, 0.0f,
     0.5f,  1.0f,  0.5f,  0.0f, 0.0f, 1.0f,   1.0f, 1.0f,
    -0.5f,  1.0f,  0.5f,  0.0f, 0.0f, 1.0f,   0.0f, 1.0f,

    -0.5f, -1.0f, -0.5f,  -1.0f, 0.0f, 0.0f,  1.0f, 0.0f,
    -0.5f, -1.0f,  0.5f,  -1.0f, 0.0f, 0.0f,  0.0f, 0.0f,
    -0.5f,  1.0f,  0.5f,  -1.0f, 0.0f, 0.0f,  0.0f, 1.0f,
    -0.5f,  1.0f, -0.5f,  -1.0f, 0.0f, 0.0f,  1.0f, 1.0f,

     0.5f, -1.0f, -0.5f,  1.0f, 0.0f, 0.0f,   0.0f, 0.0f,
     0.5f, -1.0f,  0.5f,  1.0f, 0.0f, 0.0f,   1.0f, 0.0f,
     0.5f,  1.0f,  0.5f,  1.0f, 0.0f, 0.0f,   1.0f, 1.0f,
     0.5f,  1.0f, -0.5f,  1.0f, 0.0f, 0.0f,   0.0f, 1.0f,

     -0.5f, -1.0f, -0.5f,  0.0f, -1.0f, 0.0f,  0.0f, 1.0f,
      0.5f, -1.0f, -0.5f,  0.0f, -1.0f, 0.0f,  1.0f, 1.0f,
      0.5f, -1.0f,  0.5f,  0.0f, -1.0f, 0.0f,  1.0f, 0.0f,
     -0.5f, -1.0f,  0.5f,  0.0f, -1.0f, 0.0f,  0.0f, 0.0f,

     -0.5f,  1.0f, -0.5f,  0.0f, 1.0f, 0.0f,   0.0f, 1.0f,
      0.5f,  1.0f, -0.5f,  0.0f, 1.0f, 0.0f,   1.0f, 1.0f,
      0.5f,  1.0f,  0.5f,  0.0f, 1.0f, 0.0f,   1.0f, 0.0f,
     -0.5f,  1.0f,  0.5f,  0.0f, 1.0f, 0.0f,   0.0f, 0.0f
};

// Cylinder indices
unsigned int cylinderIndices[] = {
    0, 1, 2, 2, 3, 0,
    4, 5, 6, 6, 7, 4,
    8, 9, 10, 10, 11, 8,
    12, 13, 14, 14, 15, 12,
    16, 17, 18, 18, 19, 16,
    20, 21, 22, 22, 23, 20
};

// Sphere data
std::vector<float> sphereVertices;
std::vector<unsigned int> sphereIndices;

int main() {
    std::cout << "Starting application with Assimp model loading..." << std::endl;
    std::cout << "Controls:" << std::endl;
    std::cout << "  - WASD: Move camera" << std::endl;
    std::cout << "  - Space/Shift: Move up/down" << std::endl;
    std::cout << "  - Right Click + Drag: Look around" << std::endl;
    std::cout << "  - Left Click: Pick up objects" << std::endl;
    std::cout << "  - Mouse Wheel: Zoom in/out" << std::endl;
    std::cout << "  - R: Reset camera and light position" << std::endl;
    std::cout << "  - Arrow Keys: Move light (X/Y)" << std::endl;
    std::cout << "  - Page Up/Down: Move light (Z)" << std::endl;
    std::cout << "  - +/-: Increase/decrease light intensity" << std::endl;
    std::cout << "  - L: Toggle automatic light movement" << std::endl;
    std::cout << "  - T: Toggle shadows on/off" << std::endl;
    std::cout << "  - M: Load a model (change path in code)" << std::endl;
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

    GLFWwindow* window = glfwCreateWindow(SCR_WIDTH, SCR_HEIGHT, "Physics Sandbox - Assimp Model Loading", nullptr, nullptr);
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

    // Create shader programs
    unsigned int mainShaderProgram = createShaderProgram(vertexShaderSource, fragmentShaderSource);
    unsigned int shadowShaderProgram = createShaderProgram(shadowVertexShaderSource, shadowFragmentShaderSource);
    unsigned int lightBulbShaderProgram = createShaderProgram(lightBulbVertexShaderSource, lightBulbFragmentShaderSource);

    // Generate sphere geometry
    std::cout << "Generating sphere geometry..." << std::endl;
    generateSphere(1.0f, 36, 18, sphereVertices, sphereIndices);

    // Create textures
    unsigned int cubeTexture = createCheckerboardTexture(4);
    unsigned int sphereTexture = createCheckerboardTexture(8);
    unsigned int cylinderTexture = createCheckerboardTexture(6);
    unsigned int groundTexture = createGridTexture();

    // Set up vertex data and buffers for primitive shapes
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

    // Light bulb VAO
    unsigned int lightVAO, lightVBO, lightEBO;
    glGenVertexArrays(1, &lightVAO);
    glGenBuffers(1, &lightVBO);
    glGenBuffers(1, &lightEBO);

    glBindVertexArray(lightVAO);
    glBindBuffer(GL_ARRAY_BUFFER, lightVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(cubeVertices), cubeVertices, GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, lightEBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(cubeIndices), cubeIndices, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);

    // Configure shadow mapping
    unsigned int depthMapFBO, depthMap;
    configureDepthMapFBO(depthMapFBO, depthMap);

    if (!physicsWorld.init()) {
        std::cout << "Failed to initialize physics. Exiting." << std::endl;
        glfwTerminate();
        return -1;
    }

    // Main loop
    float lightTime = 0.0f;
    while (!glfwWindowShouldClose(window)) {
        float currentFrame = glfwGetTime();
        deltaTime = currentFrame - lastFrame;
        lastFrame = currentFrame;

        if (deltaTime <= 0.0f) deltaTime = 0.016f;
        if (deltaTime > 0.1f) deltaTime = 0.1f;

        processInput(window);

        // Animate light if enabled
        if (lightMoving) {
            lightTime += deltaTime;
            lightPos.x = sin(lightTime) * 3.0f;
            lightPos.z = cos(lightTime) * 3.0f;
            lightPos.y = 7.0f + sin(lightTime * 2.0f) * 1.0f;
        }

        if (mousePressed) {
            double xpos, ypos;
            glfwGetCursorPos(window, &xpos, &ypos);

            glm::mat4 view = glm::lookAt(cameraPos, cameraPos + cameraFront, cameraUp);
            glm::mat4 projection = glm::perspective(glm::radians(fov), (float)SCR_WIDTH / (float)SCR_HEIGHT, 0.1f, 100.0f);

            physicsWorld.movePickedObject(glm::vec2(xpos, ypos), view, projection);
        }

        physicsWorld.stepSimulation(deltaTime);

        // 1. First render to depth map
        glm::mat4 lightProjection = glm::ortho(-10.0f, 10.0f, -10.0f, 10.0f, 1.0f, 20.0f);
        glm::mat4 lightView = glm::lookAt(lightPos, glm::vec3(0.0f), glm::vec3(0.0f, 1.0f, 0.0f));
        glm::mat4 lightSpaceMatrix = lightProjection * lightView;

        glViewport(0, 0, SHADOW_WIDTH, SHADOW_HEIGHT);
        glBindFramebuffer(GL_FRAMEBUFFER, depthMapFBO);
        glClear(GL_DEPTH_BUFFER_BIT);

        glUseProgram(shadowShaderProgram);
        glUniformMatrix4fv(glGetUniformLocation(shadowShaderProgram, "lightSpaceMatrix"), 1, GL_FALSE, glm::value_ptr(lightSpaceMatrix));

        // Render all physics objects to depth map
        for (int i = 0; i < physicsWorld.getObjectCount(); ++i) {
            glm::mat4 model = physicsWorld.getTransform(i);
            glUniformMatrix4fv(glGetUniformLocation(shadowShaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(model));

            if (i < 4) {
                glBindVertexArray(cubeVAO);
                glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, 0);
            }
            else if (i == 4) {
                glBindVertexArray(sphereVAO);
                glDrawElements(GL_TRIANGLES, sphereIndices.size(), GL_UNSIGNED_INT, 0);
            }
            else if (i == 5) {
                glBindVertexArray(cylinderVAO);
                glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, 0);
            }
            // Models are rendered separately below
        }

        // Render loaded models to depth map
        for (auto& loadedModel : loadedModels) {
            if (loadedModel.active && loadedModel.physicsIndex >= 0) {
                glm::mat4 model = physicsWorld.getTransform(loadedModel.physicsIndex);
                glUniformMatrix4fv(glGetUniformLocation(shadowShaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(model));
                loadedModel.model.renderShadow(shadowShaderProgram);
            }
        }

        // Render ground to depth map
        glm::mat4 groundModel = glm::mat4(1.0f);
        groundModel = glm::translate(groundModel, glm::vec3(0.0f, -0.5f, 0.0f));
        groundModel = glm::scale(groundModel, glm::vec3(20.0f, 0.1f, 20.0f));
        glUniformMatrix4fv(glGetUniformLocation(shadowShaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(groundModel));
        glBindVertexArray(cubeVAO);
        glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, 0);

        glBindFramebuffer(GL_FRAMEBUFFER, 0);

        // 2. Then render scene as normal with shadow mapping
        glViewport(0, 0, SCR_WIDTH, SCR_HEIGHT);
        glClearColor(0.05f, 0.05f, 0.05f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        // Render main objects
        glUseProgram(mainShaderProgram);

        glm::mat4 view = glm::lookAt(cameraPos, cameraPos + cameraFront, cameraUp);
        glm::mat4 projection = glm::perspective(glm::radians(fov), (float)SCR_WIDTH / (float)SCR_HEIGHT, 0.1f, 100.0f);

        // Set shader uniforms for main objects
        glUniformMatrix4fv(glGetUniformLocation(mainShaderProgram, "view"), 1, GL_FALSE, glm::value_ptr(view));
        glUniformMatrix4fv(glGetUniformLocation(mainShaderProgram, "projection"), 1, GL_FALSE, glm::value_ptr(projection));
        glUniformMatrix4fv(glGetUniformLocation(mainShaderProgram, "lightSpaceMatrix"), 1, GL_FALSE, glm::value_ptr(lightSpaceMatrix));
        glUniform3fv(glGetUniformLocation(mainShaderProgram, "viewPos"), 1, glm::value_ptr(cameraPos));

        // Set shadow properties
        glUniform1i(glGetUniformLocation(mainShaderProgram, "shadowsEnabled"), shadowsEnabled);
        glUniform1f(glGetUniformLocation(mainShaderProgram, "shadowBias"), shadowBias);
        glUniform1i(glGetUniformLocation(mainShaderProgram, "shadowMap"), 0);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, depthMap);

        // Set point light properties
        glUniform3fv(glGetUniformLocation(mainShaderProgram, "light.position"), 1, glm::value_ptr(lightPos));
        glUniform3fv(glGetUniformLocation(mainShaderProgram, "light.color"), 1, glm::value_ptr(lightColor));
        glUniform1f(glGetUniformLocation(mainShaderProgram, "light.intensity"), lightIntensity);
        glUniform1f(glGetUniformLocation(mainShaderProgram, "light.constant"), 1.0f);
        glUniform1f(glGetUniformLocation(mainShaderProgram, "light.linear"), 0.09f);
        glUniform1f(glGetUniformLocation(mainShaderProgram, "light.quadratic"), 0.032f);

        // Render physics objects with textures
        for (int i = 0; i < physicsWorld.getObjectCount(); ++i) {
            glm::mat4 model = physicsWorld.getTransform(i);
            glUniformMatrix4fv(glGetUniformLocation(mainShaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(model));
            glUniform1i(glGetUniformLocation(mainShaderProgram, "isGround"), 0);
            glUniform3fv(glGetUniformLocation(mainShaderProgram, "materialColor"), 1, glm::value_ptr(glm::vec3(0.8f, 0.8f, 0.8f)));

            if (i < 4) {
                glUniform1i(glGetUniformLocation(mainShaderProgram, "useTexture"), 1);
                glActiveTexture(GL_TEXTURE1);
                glBindTexture(GL_TEXTURE_2D, cubeTexture);
                glUniform1i(glGetUniformLocation(mainShaderProgram, "texture1"), 1);
                glBindVertexArray(cubeVAO);
                glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, 0);
            }
            else if (i == 4) {
                glUniform1i(glGetUniformLocation(mainShaderProgram, "useTexture"), 1);
                glActiveTexture(GL_TEXTURE1);
                glBindTexture(GL_TEXTURE_2D, sphereTexture);
                glUniform1i(glGetUniformLocation(mainShaderProgram, "texture1"), 1);
                glBindVertexArray(sphereVAO);
                glDrawElements(GL_TRIANGLES, sphereIndices.size(), GL_UNSIGNED_INT, 0);
            }
            else if (i == 5) {
                glUniform1i(glGetUniformLocation(mainShaderProgram, "useTexture"), 1);
                glActiveTexture(GL_TEXTURE1);
                glBindTexture(GL_TEXTURE_2D, cylinderTexture);
                glUniform1i(glGetUniformLocation(mainShaderProgram, "texture1"), 1);
                glBindVertexArray(cylinderVAO);
                glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, 0);
            }
            // Models are rendered separately below
        }

        // Render loaded models
        for (auto& loadedModel : loadedModels) {
            if (loadedModel.active && loadedModel.physicsIndex >= 0) {
                glm::mat4 model = physicsWorld.getTransform(loadedModel.physicsIndex);
                glUniformMatrix4fv(glGetUniformLocation(mainShaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(model));
                glUniform1i(glGetUniformLocation(mainShaderProgram, "isGround"), 0);
                loadedModel.model.render(mainShaderProgram);
            }
        }

        // Render ground with texture
        groundModel = glm::mat4(1.0f);
        groundModel = glm::translate(groundModel, glm::vec3(0.0f, -0.5f, 0.0f));
        groundModel = glm::scale(groundModel, glm::vec3(20.0f, 0.1f, 20.0f));
        glUniformMatrix4fv(glGetUniformLocation(mainShaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(groundModel));
        glUniform1i(glGetUniformLocation(mainShaderProgram, "useTexture"), 1);
        glUniform1i(glGetUniformLocation(mainShaderProgram, "isGround"), 1);
        glUniform3fv(glGetUniformLocation(mainShaderProgram, "materialColor"), 1, glm::value_ptr(glm::vec3(0.3f, 0.3f, 0.3f)));

        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, groundTexture);
        glUniform1i(glGetUniformLocation(mainShaderProgram, "texture1"), 1);

        glBindVertexArray(cubeVAO);
        glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, 0);

        // Render light bulb
        glUseProgram(lightBulbShaderProgram);
        glUniformMatrix4fv(glGetUniformLocation(lightBulbShaderProgram, "view"), 1, GL_FALSE, glm::value_ptr(view));
        glUniformMatrix4fv(glGetUniformLocation(lightBulbShaderProgram, "projection"), 1, GL_FALSE, glm::value_ptr(projection));

        glm::mat4 lightModel = glm::mat4(1.0f);
        lightModel = glm::translate(lightModel, lightPos);
        lightModel = glm::scale(lightModel, glm::vec3(0.2f));
        glUniformMatrix4fv(glGetUniformLocation(lightBulbShaderProgram, "model"), 1, GL_FALSE, glm::value_ptr(lightModel));
        glUniform3fv(glGetUniformLocation(lightBulbShaderProgram, "lightColor"), 1, glm::value_ptr(lightColor * lightIntensity));

        glBindVertexArray(lightVAO);
        glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, 0);

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    // Cleanup
    glDeleteVertexArrays(1, &cubeVAO);
    glDeleteVertexArrays(1, &sphereVAO);
    glDeleteVertexArrays(1, &cylinderVAO);
    glDeleteVertexArrays(1, &lightVAO);
    glDeleteBuffers(1, &cubeVBO);
    glDeleteBuffers(1, &sphereVBO);
    glDeleteBuffers(1, &cylinderVBO);
    glDeleteBuffers(1, &lightVBO);
    glDeleteBuffers(1, &cubeEBO);
    glDeleteBuffers(1, &sphereEBO);
    glDeleteBuffers(1, &cylinderEBO);
    glDeleteBuffers(1, &lightEBO);
    glDeleteTextures(1, &cubeTexture);
    glDeleteTextures(1, &sphereTexture);
    glDeleteTextures(1, &cylinderTexture);
    glDeleteTextures(1, &groundTexture);
    glDeleteTextures(1, &depthMap);
    glDeleteFramebuffers(1, &depthMapFBO);
    glDeleteProgram(mainShaderProgram);
    glDeleteProgram(shadowShaderProgram);
    glDeleteProgram(lightBulbShaderProgram);

    glfwTerminate();

    std::cout << "Application terminated successfully!" << std::endl;
    return 0;
}