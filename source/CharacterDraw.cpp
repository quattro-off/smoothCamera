#include "CharacterDraw.h"

#include "ModelColors.h"
#include "PartDraw.h"


namespace
{

// Часть в осях мира: рамка части, умноженная на рамку владельца.
void    draw_part_in(const osg::Matrixd& _owner, const Part& _part)
{
    draw_part(_owner, _part.center, _part.size, raylib_color(_part.material));
}

}


void draw_character(const Character& _character)
{
    // Тело задано в осях персонажа, правая рука и ружьё - в осях своих рамок. Матрица части
    // в осях мира - её рамка, умноженная на рамку персонажа.
    const osg::Matrixd character_frame = _character.frame();

    for (const Part& part : body_parts(_character.locomotion.action()))
        draw_part_in(character_frame, part);

    draw_part_in(_character.right_arm_frame() * character_frame, right_arm_part());

    const osg::Matrixd rifle_in_world = _character.rifle_frame() * character_frame;
    for (const RiflePart& part : rifle_parts())
        draw_part(rifle_in_world, part.center, part.size, raylib_color(part_material(part.material)));
}
