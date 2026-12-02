#include "connected_mechanics_sim/project/project_quit.h"
#import <Cocoa/Cocoa.h>
#include "connected_mechanics_sim/project/project_dialog.h"
#include <string.h>
#include "connected_mechanics_sim/review/review.h"

int connected_mechanics_sim_native_save_path(const char *root, const char *name, char *path, size_t capacity) {
    if (!root || !name || !path || capacity == 0u) return -1;
    @autoreleasepool {
        NSSavePanel *panel = [NSSavePanel savePanel];
        [panel setTitle:@"Save Experiment As"];
        [panel setMessage:@"Save the applied experiment in your Projects folder. Apply or Revert edits before saving."];
        [panel setDirectoryURL:[NSURL fileURLWithPath:[NSString stringWithUTF8String:root] isDirectory:YES]];
        [panel setCanCreateDirectories:YES];
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
        [panel setAllowedFileTypes:@[@"cms"]];
#pragma clang diagnostic pop
        [panel setAllowsOtherFileTypes:NO];
        NSString *suggestion = [NSString stringWithUTF8String:name];
        if ([[suggestion pathExtension] isEqualToString:@"cms"]) suggestion = [suggestion stringByDeletingPathExtension];
        [panel setNameFieldStringValue:suggestion];
        if ([panel runModal] != NSModalResponseOK) return 0;
        const char *selected = [[[panel URL] path] fileSystemRepresentation];
        if (!selected || strlen(selected) >= capacity) return -1;
        memcpy(path, selected, strlen(selected) + 1u);
        return 1;
    }
}

int connected_mechanics_sim_native_open_path(const char *root, char *path, size_t capacity) {
    if (!root || !path || capacity == 0u) return -1;
    @autoreleasepool {
        NSOpenPanel *panel = [NSOpenPanel openPanel];
        [panel setTitle:@"Open Experiment"];
        [panel setCanChooseDirectories:NO];
        [panel setAllowsMultipleSelection:NO];
        [panel setDirectoryURL:[NSURL fileURLWithPath:[NSString stringWithUTF8String:root] isDirectory:YES]];
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
        [panel setAllowedFileTypes:@[@"cms", @"cmsproj"]];
#pragma clang diagnostic pop
        if ([panel runModal] != NSModalResponseOK) return 0;
        const char *selected = [[[panel URL] path] fileSystemRepresentation];
        if (!selected || strlen(selected) >= capacity) return -1;
        memcpy(path, selected, strlen(selected) + 1u);
        return 1;
    }
}

int connected_mechanics_sim_native_unsaved_choice(void) {
    @autoreleasepool {
        NSAlert *alert = [[NSAlert alloc] init];
        [alert setMessageText:@"Save changes before opening another experiment?"];
        [alert setInformativeText:@"Save keeps the applied experiment. Discard opens the selected file without saving these changes."];
        [alert addButtonWithTitle:@"Cancel"];
        [alert addButtonWithTitle:@"Save"];
        [alert addButtonWithTitle:@"Discard"];
        NSModalResponse choice = [alert runModal];
        [alert release];
        return choice == NSAlertSecondButtonReturn ? 2 : choice == NSAlertThirdButtonReturn ? 1 : 0;
    }
}

int connected_mechanics_sim_native_quit_choice(bool draft, bool world) {
    @autoreleasepool {
        NSAlert *alert=[[NSAlert alloc] init];
        if(world) {
            [alert setMessageText:@"Unsaved legacy experiment"];
            [alert setInformativeText:@"World presets cannot be saved as .cms. Cancel and return to a legacy preset to save that experiment. Discard & Quit closes this session without saving the legacy changes or the world."];
            [alert addButtonWithTitle:@"Cancel"];
            [alert addButtonWithTitle:@"Discard & Quit"];
            NSModalResponse choice=[alert runModal];[alert release];
            return choice==NSAlertSecondButtonReturn?1:0;
        }
        [alert setMessageText:@"Save changes before quitting?"];
        [alert setInformativeText:draft?
            @"Apply & Save applies your draft and saves the experiment before quitting. If saving fails, the applied changes remain open. Discard quits without saving your changes.":
            @"Save keeps the applied experiment before quitting. Discard quits without saving your changes."];
        [alert addButtonWithTitle:@"Cancel"];
        [alert addButtonWithTitle:draft?@"Apply & Save":@"Save"];
        [alert addButtonWithTitle:@"Discard & Quit"];
        NSModalResponse choice=[alert runModal];[alert release];
        return choice==NSAlertSecondButtonReturn?2:choice==NSAlertThirdButtonReturn?1:0;
    }
}

int cms_review_choose(int kind,char *out,size_t cap) {
    @autoreleasepool {
        NSOpenPanel *panel=[NSOpenPanel openPanel];
        [panel setTitle:kind==2?@"Open sealed 3D review catalog":kind==0?@"Open sealed result or variation set":@"Select the original job request"];
        [panel setMessage:kind==2?@"Choose a review_3d.json catalog; every seal is reverified before replacing the view.":kind==0?@"Choose a result or variation-set directory. Verification runs before display.":@"Choose the original request JSON to bind this result to your intended job."];
        [panel setCanChooseDirectories:kind==0];[panel setCanChooseFiles:kind!=0];
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
        [panel setAllowedFileTypes:nil];
#pragma clang diagnostic pop
        [panel setAllowsOtherFileTypes:YES];[panel setAllowsMultipleSelection:NO];
        if([panel runModal]!=NSModalResponseOK)return 0;
        const char *path=[[[panel URL] path] fileSystemRepresentation];
        if(!path||strlen(path)>=cap)return -1;memcpy(out,path,strlen(path)+1);return 1;
    }
}
