#version 330

in vec2 fragTexCoord;
out vec4 finalColor;
flat in uint colorId;
//a mirror to what's CPU side, indexing is doubled, for example a voxel of ID 1 you index as 2, and if you want the darkened version you do x*2+1, so 3
//so for brown it's 4, darkened brown 5 ratatata you see how it goes
const uvec4 colors[32] = uvec4[](
    uvec4(130, 130, 130, 255), // GRAY 0
    uvec4( 80,  80,  80, 255), // DARKGRAY 1
    uvec4(127, 106,  79, 255), // BROWN 2
    uvec4( 76,  63,  47, 255), // DARKBROWN 3
    uvec4(  0, 228,  48, 255), // GREEN 4 
    uvec4(  0, 117,  44, 255), // DARKGREEN 5
    uvec4(230,  41,  55, 255), // RED 6
    uvec4(190,  33,  55, 255), // MAROON 7
    uvec4(  0, 121, 241, 255), // BLUE 8
    uvec4(  0,  82, 172, 255), // DARKBLUE 9 
    uvec4(253, 249,   0, 255), // YELLOW 10
    uvec4(204, 172,   0, 255), // DARKYELLOW 11
    uvec4(  0, 117,  44, 255), // DARKGREEN 12
    uvec4(  0,  72,  26, 255), // DARKERGREEN 13 
    uvec4( 76,  63,  47, 255), // DARKBROWN 14 
    uvec4( 46,  37,  28, 255), // DARKERBROWN 15
    uvec4(255, 255, 255, 255), // WHITE 16
    uvec4(220, 220, 220, 255), // OFFWHITE 17
    uvec4(200, 200, 200, 255), // LIGHTGRAY 18
    uvec4(160, 160, 160, 255), // MEDIUMGRAY 19
    uvec4( 80,  80,  80, 255), // DARKGRAY 20
    uvec4( 45,  45,  45, 255), // DARKERGRAY 21
    uvec4(  0, 158,  47, 255), // LIME 22
    uvec4(  0, 105,  31, 255), // DARKLIME 23
    uvec4(211, 176, 131, 255), // BEIGE 24
    uvec4(166, 132,  93, 255), // DARKBEIGE 25
    uvec4(255, 161,   0, 255), // ORANGE 27
    uvec4(204, 104,   0, 255), // DARKORANGE 28
    uvec4(200, 122, 255, 255), // PURPLE 29
    uvec4(112,  31, 126, 255), // DARKPURPLE 30
    uvec4(102, 191, 255, 255), // SKYBLUE 31
    uvec4( 55, 139, 204, 255)  // DARKSKYBLUE 32 
);
void main() {
    if (fragTexCoord.x > 1.0 || fragTexCoord.y > 1.0)
        discard;

    finalColor = vec4(colors[colorId - 2u]) / 255.0;
}