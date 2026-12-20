#version 330

in vec2 fragTexCoord;
out vec4 finalColor;
in vec4 fragColor;

void main() {
    if (fragTexCoord.x > 1.0 || fragTexCoord.y > 1.0)
        discard;

    finalColor = fragColor;
}