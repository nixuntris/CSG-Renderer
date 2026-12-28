#version 330

in vec3 vertexPosition;
in vec4 vertexColor;

uniform mat4 mvp;

out vec2 fragTexCoord;
flat out uint colorId;

const vec2 uvs[3] = vec2[3](
    vec2(0,0),
    vec2(2,0),
    vec2(0,2)
);

void main() {
    fragTexCoord = uvs[gl_VertexID % 3];
    colorId = uint(vertexColor);
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}